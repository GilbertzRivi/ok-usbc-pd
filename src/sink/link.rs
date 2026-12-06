//! What the sink engine and downstream tell each other (feature `sink`): the
//! engine's states (9.2.4, 9.2.5.2), its events and its status, and
//! `SinkLink`, which carries them out and the sink's `Want` in. A `SinkLink`
//! is shared by the engine and downstream; there are no statics, so two ports
//! can run in one process.

use core::cell::Cell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::signal::Signal;

use super::policy::{SinkContract, SourceCaps, Want};
use crate::battery::{Battery, BatteryCell};
use crate::codec::frame::Sop;
use crate::heartbeat::Heartbeat;
use crate::message::Message;
use crate::message::blocks::{
    BatteryRef, MAX_EPR_PDOS, MAX_SPR_PDOS, ManufacturerInfo, PpsStatus,
    SourceCapabilitiesExtended, Status,
};
use crate::message::header::{DataType, ExtendedType, SpecRevision};
use crate::message::objects::{EprEnterFailure, Revision, SourceInfo};
use crate::message::pdo::SourcePdo;
use crate::message::vdo::CableCapabilities;
use crate::phy::CcLine;
use crate::port::RpCurrent;
use crate::queue::{Queue, StatusCell};

/// The capacity of the event queue (`SinkLink::events`). `SinkLink::report`
/// drops an event that does not fit and counts it.
const EVENTS: usize = 32;

/// What the engine tells downstream, and what downstream asks of it. On a
/// two-core chip with the engine on the PD core, read it from the other core
/// with `status` and `try_next_event` on a timer, not with the async calls: a
/// waker registered from the other core is woken from the PD core under the
/// queue's lock, which can hold interrupts off on the PD core long enough to
/// lose a frame.
pub struct SinkLink<M: RawMutex> {
    /// Beats while the engine runs (`heartbeat`).
    pub(crate) heartbeat: Heartbeat,
    /// The events for downstream, in order.
    events: Queue<M, SinkEvent, EVENTS>,
    /// The last status `publish` stored.
    status: StatusCell<M, SinkStatus>,
    /// The `Want` of the last `SinkLink::want` call, for the engine.
    pub(crate) want: Signal<M, Want>,
    /// The value of the last `SinkLink::allow_epr` call, for the engine.
    #[cfg(feature = "experimental-epr")]
    pub(crate) epr_allowed: Signal<M, bool>,
    /// The value of the last `SinkLink::request_vconn` call, for the engine.
    #[cfg(feature = "sink-cable")]
    pub(crate) vconn: Signal<M, bool>,
    /// The questions of `SinkLink::ask` not yet taken, one bit each
    /// (`SinkQuery::bit`).
    questions: Mutex<M, Cell<u8>>,
    /// The product's batteries (`set_battery`).
    pub(crate) batteries: BatteryCell<M>,
    /// Wakes Ready for `epr_allowed`, `vconn`, `questions` or a battery.
    pub(crate) poke: Signal<M, ()>,
}

impl<M: RawMutex> SinkLink<M> {
    /// A link with the status idle and no events.
    pub const fn new() -> Self {
        SinkLink {
            heartbeat: Heartbeat::new(),
            events: Queue::new(),
            status: StatusCell::new(SinkStatus::IDLE),
            want: Signal::new(),
            #[cfg(feature = "experimental-epr")]
            epr_allowed: Signal::new(),
            #[cfg(feature = "sink-cable")]
            vconn: Signal::new(),
            questions: Mutex::new(Cell::new(0)),
            batteries: BatteryCell::new(),
            poke: Signal::new(),
        }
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

    /// Tells the engine whether the sink should supply VCONN (7.13, feature
    /// `sink-cable`; without it the sink never takes VCONN and answers a
    /// VCONN_Swap with Not_Supported). `true`: it sends VCONN_Swap in Ready to
    /// take it over (if the board can, see `Vconn::can_supply`) and accepts
    /// the source's offer of it; once it is the VCONN source it answers the
    /// source's VCONN_Swap with Wait. `false`: it hands VCONN back and rejects
    /// the source's offer of it.
    /// Before the first call it takes VCONN only when the source offers it,
    /// and gives it back when asked. Reject or Not_Supported from the source
    /// ends the try until the next call.
    #[cfg(feature = "sink-cable")]
    pub fn request_vconn(&self, vconn: bool) {
        self.vconn.signal(vconn);
        self.poke.signal(());
    }

    /// Sets whether EPR Mode is allowed (feature `experimental-epr`); it is
    /// allowed at the start. Not allowed, a sink in EPR Mode asks for an SPR
    /// PDO if its contract is an EPR one, then sends EPR Mode Exit (7.30.7.1),
    /// and enters EPR Mode no more until it is allowed again.
    #[cfg(feature = "experimental-epr")]
    pub fn allow_epr(&self, allowed: bool) {
        self.epr_allowed.signal(allowed);
        self.poke.signal(());
    }

    /// Declares the battery at `reference` (0 to 3 fixed, 4 to 7 hot
    /// swappable), or with `None` a hot swappable slot without one, for a
    /// product with batteries; call it again whenever the battery changes.
    /// The engine answers Get_Battery_Cap, Get_Battery_Status and
    /// Get_Manufacturer_Info for a battery from it, counts the batteries in
    /// Sink_Capabilities_Extended, and sends an Alert with Battery Status
    /// Change when a declared battery starts or stops charging or
    /// discharging, or comes or goes (6.4.5, PE_SNK_Send_Sink_Alert 9.2.8.3.1).
    /// Without any call the battery messages get Not_Supported. Returns
    /// `false`, and changes nothing, for a reference past 7.
    pub fn set_battery(&self, reference: BatteryRef, battery: Option<Battery>) -> bool {
        let set = self.batteries.set(reference, battery);
        self.poke.signal(());
        set
    }

    /// Asks the source `query` in Ready, at the next chance, in PD 3.x only.
    /// The answer goes into `SinkStatus::source` and `SinkEvent::Answered`
    /// follows; Not_Supported, no answer within tSenderResponse, PD 2.0 or a
    /// detach give `SinkEvent::NotAnswered`. Questions asked again before the
    /// engine took them are asked once; different ones go one after the
    /// other, in the order of `SinkQuery::ALL`.
    pub fn ask(&self, query: SinkQuery) {
        self.questions
            .lock(|questions| questions.set(questions.get() | query.bit()));
        self.poke.signal(());
    }

    /// Takes the first question of `ask` that waits. Returns `None` if none
    /// does.
    pub(crate) fn take_question(&self) -> Option<SinkQuery> {
        self.questions.lock(|questions| {
            let query = SinkQuery::ALL
                .into_iter()
                .find(|query| questions.get() & query.bit() != 0)?;
            questions.set(questions.get() & !query.bit());
            Some(query)
        })
    }

    /// Drops the questions that wait: the source they were for is gone.
    pub(crate) fn drop_questions(&self) -> u8 {
        self.questions.lock(|questions| questions.replace(0))
    }

    /// Sets what the sink asks for: the engine sends a new Request in Ready,
    /// and keeps the `Want` for the next sources.
    pub fn want(&self, want: Want) {
        self.want.signal(want);
    }

    /// The last published status.
    pub fn status(&self) -> SinkStatus {
        self.status.get()
    }

    /// Returns once the status changed since the last call.
    pub async fn status_changed(&self) {
        self.status.changed().await;
    }

    /// Waits for the next event.
    pub async fn next_event(&self) -> SinkEvent {
        self.events.next().await
    }

    /// The next event. Returns `None` if none is queued.
    pub fn try_next_event(&self) -> Option<SinkEvent> {
        self.events.try_next()
    }

    /// Events lost because nobody drained them, since the last call.
    /// Call it from one task only: two tasks calling it at once can both get
    /// the same entries.
    pub fn take_dropped_events(&self) -> u32 {
        self.events.take_dropped()
    }

    /// Queues `event` for downstream. If the queue is full the event is
    /// dropped and counted.
    pub(crate) fn report(&self, event: SinkEvent) {
        self.events.push(event);
    }

    /// Stores `status`, which differs from the last one, and signals
    /// `status_changed`.
    pub(crate) fn publish(&self, status: &SinkStatus) {
        self.status.publish(status);
    }
}

impl<M: RawMutex> Default for SinkLink<M> {
    fn default() -> Self {
        Self::new()
    }
}

/// What the engine last published: the attach, the source's capabilities, the
/// contract and the state. Read it with `SinkLink::status`.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SinkStatus {
    /// The CC line the source is on. It is `None` while no source is attached.
    pub attached: Option<CcLine>,
    /// What the source's Rp offered at the attach. It is `None` while no
    /// source is attached, and if the port read no Rp.
    pub rp: Option<RpCurrent>,
    /// The PDOs of the source's last Source_Capabilities, empty before the
    /// first one of this attach; in EPR Mode the SPR part of its last
    /// EPR_Source_Capabilities.
    pub caps: SourceCaps,
    /// In EPR Mode, the EPR PDOs of the last EPR_Source_Capabilities, from
    /// object position 8; else empty.
    pub epr_caps: heapless::Vec<SourcePdo, { MAX_EPR_PDOS - MAX_SPR_PDOS }>,
    /// Whether the sink is in EPR Mode (7.30).
    pub epr: bool,
    /// The sink supplies VCONN, after a VCONN Swap (feature `sink-cable`;
    /// always `false` without it).
    pub vconn_source: bool,
    /// The cable from Discover Identity on SOP' while the sink was the
    /// VCONN source (feature `sink-cable`). It is `None` without such an
    /// answer.
    pub cable_plug: Option<CableCapabilities>,
    /// The Explicit Contract. It is `None` before the first PS_RDY and from
    /// the start of a Hard Reset's transition to default; a Soft Reset keeps
    /// it (7.1.1).
    pub contract: Option<SinkContract>,
    /// The Specification Revision of the session. It is `None` while no source
    /// is attached, and 3.0 from the attach until the source's first message
    /// says otherwise.
    pub revision: Option<SpecRevision>,
    /// The source's answers to `SinkLink::ask` in this attach.
    pub source: SourceAnswers,
    /// The state the engine is in.
    pub state: SinkState,
}

impl SinkStatus {
    /// The status with no source attached.
    pub const IDLE: SinkStatus = SinkStatus {
        attached: None,
        rp: None,
        caps: heapless::Vec::new(),
        epr_caps: heapless::Vec::new(),
        epr: false,
        vconn_source: false,
        cable_plug: None,
        contract: None,
        revision: None,
        source: SourceAnswers::NONE,
        state: SinkState::Idle,
    };
}

/// A question of the sink to the source (`SinkLink::ask`), asked in Ready as an
/// AMS of the sink.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SinkQuery {
    /// Get_PPS_Status (6.3.20, 9.2.11.3): the PPS_Status Data Block (6.5.13)
    /// of a source in a PPS contract. Required of a sink that supports SPR
    /// PPS (Table 7.4).
    PpsStatus,
    /// Get_Status (6.3.18, 9.2.11.1): the Status Data Block (6.5.3). The
    /// engine asks it by itself after an Alert of the source that is not
    /// about a battery (7.14.1).
    Status,
    /// Get_Source_Cap_Extended (6.3.17): the Source Capabilities Extended
    /// Data Block (6.5.2).
    SourceCapabilitiesExtended,
    /// Get_Source_Info (6.3.23, 9.2.10.1): Source_Info (6.4.10).
    SourceInfo,
    /// Get_Revision (6.3.24, 9.2.16.1): Revision (6.4.11).
    Revision,
    /// Get_Manufacturer_Info for the port (6.5.7, 9.2.14.1):
    /// Manufacturer_Info (6.5.8).
    ManufacturerInfo,
    /// Get_Source_Cap (6.3.7, 9.2.4.12): the source's caps again, which the
    /// sink evaluates and requests from as any caps (`SinkStatus::caps`). Not
    /// in EPR Mode, where unasked SPR caps would end it.
    SourceCapabilities,
}

impl SinkQuery {
    /// Every question, in the order the engine asks the waiting ones.
    pub const ALL: [SinkQuery; 7] = [
        SinkQuery::PpsStatus,
        SinkQuery::Status,
        SinkQuery::SourceCapabilitiesExtended,
        SinkQuery::SourceInfo,
        SinkQuery::Revision,
        SinkQuery::ManufacturerInfo,
        SinkQuery::SourceCapabilities,
    ];

    /// The question's bit among the waiting ones (`SinkLink::ask`).
    pub(crate) const fn bit(self) -> u8 {
        1 << self as u8
    }
}

/// What the source answered to `SinkLink::ask`, kept for the attach: each
/// field is `None` until the source answered that question, and keeps the last
/// answer.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SourceAnswers {
    /// The PPS Status Data Block (Table 6.58).
    pub pps_status: Option<PpsStatus>,
    /// The Status Data Block (Table 6.51).
    pub status: Option<Status>,
    /// The Source Capabilities Extended Data Block (Table 6.50).
    pub capabilities_extended: Option<SourceCapabilitiesExtended>,
    /// Source_Info (Tables 6.29, 6.30).
    pub info: Option<SourceInfo>,
    /// Revision (Table 6.31).
    pub revision: Option<Revision>,
    /// Manufacturer_Info of the port (Table 6.57).
    pub manufacturer: Option<ManufacturerInfo>,
}

impl SourceAnswers {
    /// No answer yet.
    pub const NONE: SourceAnswers = SourceAnswers {
        pps_status: None,
        status: None,
        capabilities_extended: None,
        info: None,
        revision: None,
        manufacturer: None,
    };

    /// Keeps `answer` if it is the answer to `query`. Returns whether it was.
    /// Every answer is one chunk: the blocks are 26 bytes at most.
    pub(crate) fn take(&mut self, query: SinkQuery, answer: &Message) -> bool {
        let data = || answer.extended_data().unwrap_or(&[]);
        match query {
            SinkQuery::PpsStatus if answer.is(ExtendedType::PpsStatus) => {
                self.pps_status = Some(PpsStatus::parse(data()));
            }
            SinkQuery::Status if answer.is(ExtendedType::Status) => {
                self.status = Some(Status::parse(data()));
            }
            SinkQuery::SourceCapabilitiesExtended
                if answer.is(ExtendedType::SourceCapabilitiesExtended) =>
            {
                self.capabilities_extended = Some(SourceCapabilitiesExtended::parse(data()));
            }
            SinkQuery::SourceInfo => match answer.source_info() {
                Some((sido1, sido2)) => self.info = Some(SourceInfo::from_sidos(sido1, sido2)),
                None => return false,
            },
            SinkQuery::Revision if answer.is(DataType::Revision) => {
                self.revision = Some(Revision::from_bits(answer.object(0).unwrap_or(0)));
            }
            SinkQuery::ManufacturerInfo if answer.is(ExtendedType::ManufacturerInfo) => {
                self.manufacturer = Some(ManufacturerInfo::parse(data()));
            }
            _ => return false,
        }
        true
    }
}

/// What the engine reports to downstream, in order.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SinkEvent {
    /// Every state the engine enters; the status misses the quick ones.
    State(SinkState),
    /// The engine sent a Hard Reset, for this reason.
    HardReset(SinkHardResetReason),
    /// The source answered a Request with Reject.
    Rejected,
    /// The source answered a question of `SinkLink::ask`; the answer is in
    /// `SinkStatus::source` (for `SinkQuery::SourceCapabilities`, in
    /// `SinkStatus::caps`).
    Answered(SinkQuery),
    /// A question of `SinkLink::ask` got no answer: Not_Supported, nothing
    /// within tSenderResponse, a PD 2.0 source, EPR Mode for
    /// `SinkQuery::SourceCapabilities`, or the source left.
    NotAnswered(SinkQuery),
    /// The source sent Not_Supported outside an AMS of the sink
    /// (PE_SNK_Not_Supported_Received, 9.2.7.2.2).
    NotSupportedReceived,
    /// The source answered a Request with Wait. Under a contract the Request
    /// goes again after 100 ms (tSinkRequest); without one the sink goes back
    /// to `SinkState::WaitCaps`.
    Wait,
    /// EPR Mode entered: the source sent Enter Succeeded (7.30.1 step 8).
    EprEntered,
    /// The EPR Mode entry failed: Enter Failed with its reason, or `None` for
    /// no answer or another message. The sink Soft Resets and stays in SPR
    /// for the rest of the attach; after "Source unable" it tries again
    /// 10 s later, 3 times at most.
    EprEntryFailed(Option<EprEnterFailure>),
    /// EPR Mode exited (7.30.7.1): on the source's Exit or the sink's.
    EprExited,
    /// A VCONN Swap is done: the sink supplies VCONN now, or the source.
    VconnSwapped {
        /// The sink supplies VCONN.
        vconn_source: bool,
    },
    /// The cable plug's answer to Discover Identity (feature `sink-cable`).
    CableIdentified(CableCapabilities),
    /// A plug of an active cable answered Get_Status (Table 6.52, feature
    /// `sink-cable`).
    CableStatus {
        /// SOP' or SOP''.
        sop: Sop,
        /// Its internal temperature in degrees C. It is `None` if the plug does
        /// not support it.
        temperature: Option<u8>,
        /// The plug is in Thermal Shutdown.
        thermal_shutdown: bool,
    },
}

/// The state of the sink policy engine, after the Sink Port state machine
/// (9.2.4, 9.2.5.2). `SinkStatus` and `SinkEvent::State` report it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SinkState {
    /// No source is attached.
    Idle,
    /// PE_SNK_Startup (9.2.4.1): the protocol layer is reset.
    Startup,
    /// PE_SNK_Wait_for_Capabilities (9.2.4.3): waits for the source's
    /// Source_Capabilities.
    WaitCaps,
    /// PE_SNK_Evaluate_Capability (9.2.4.4): picks the Request from the
    /// source's capabilities and what downstream wants.
    Evaluate,
    /// PE_SNK_Select_Capability (9.2.4.5): sends the Request and waits for
    /// the source's answer.
    SelectCapability,
    /// PE_SNK_Transition_Sink (9.2.4.6): the source accepted the Request;
    /// waits for its PS_RDY.
    TransitionSink,
    /// PE_SNK_Ready (9.2.4.7): answers the source's messages and sends a new
    /// Request on a new `Want`, after a Wait, or to keep a PPS contract alive.
    Ready,
    /// PE_SNK_Send_Sink_Alert (9.2.8.3.1): an Alert with Battery Status
    /// Change goes out for the batteries of `SinkLink::set_battery` that
    /// changed.
    Alert,
    /// A question of `SinkLink::ask` is out (PE_SNK_Get_PPS_Status and the
    /// other Get states of 9.2.10 to 9.2.16, PE_SNK_Get_Source_Cap 9.2.4.12);
    /// the answer is awaited for tSenderResponse.
    Query,
    /// PE_BIST_Carrier_Mode (9.2.26.4.1.1): the source's BIST message at a
    /// 5 V Fixed contract; the port sends the carrier for tBISTContMode,
    /// then the sink goes to `TransitionToDefault` as the source cycles VBUS.
    BistCarrier,
    /// PE_BIST_Test_Data (9.2.26.4.2.1): the source's BIST message at a 5 V
    /// Fixed contract; the port answers every message with GoodCRC and the
    /// sink sends nothing until the tester's Hard Reset.
    BistTestData,
    /// PE_SNK_Send_EPR_Mode_Entry and PE_SNK_EPR_Mode_Wait_For_Response
    /// (9.2.26.3.2): EPR_Mode (Enter) is out, the source's Enter Acknowledged
    /// and Enter Succeeded are awaited within tEnterEPR.
    EprEntry,
    /// PE_SNK_EPR_Keep_Alive (9.2.4.11): EPR_Keep_Alive is out, its Ack is
    /// awaited.
    EprKeepAlive,
    /// PE_SNK_Send_EPR_Mode_Exit (9.2.26.3.4): the sink leaves EPR Mode,
    /// downstream no longer allows it (`SinkLink::allow_epr`).
    EprExit,
    /// A VCONN Swap (9.2.21, feature `sink-cable`): the source's, or one
    /// the sink sends because downstream asked for it
    /// (`SinkLink::request_vconn`).
    VconnSwap,
    /// The sink as the VCONN source talks to the cable plugs (feature
    /// `sink-cable`): their Soft Reset after taking VCONN, Discover
    /// Identity, an active cable's Status.
    Cable,
    /// PE_SNK_Send_Soft_Reset (9.2.5.2.1): the sink sends a Soft_Reset.
    SoftReset,
    /// PE_SNK_Soft_Reset (9.2.5.2.2): the source sent a Soft_Reset; the
    /// protocol layer is reset and the sink answers with Accept.
    AcceptSoftReset,
    /// PE_SNK_Hard_Reset (9.2.4.8): the sink sends Hard Reset signaling.
    HardReset,
    /// PE_SNK_Transition_to_default (9.2.4.9): after a Hard Reset, sent or
    /// received. The load goes to Sink Standby while VBUS is cycled.
    TransitionToDefault,
    /// No PD from the source, or no caps the sink can use: USB Type-C
    /// current only.
    NoPd,
    /// The source is gone; the attach session is over.
    Detached,
}

/// Why the engine sent a Hard Reset.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SinkHardResetReason {
    /// No Source_Capabilities came within SinkWaitCapTimer.
    NoCaps,
    /// The caps have no vSafe5V Fixed PDO.
    InvalidCaps,
    /// No answer to the Request came within SenderResponseTimer.
    NoAnswer,
    /// No PS_RDY came within PSTransitionTimer.
    NoPsRdy,
    /// A Protocol Error while the supply changes (9.2.4.6).
    TransitionError,
    /// The source did not answer the sink's Soft_Reset with Accept: it sent
    /// something else, or nothing in time.
    SoftResetNotAccepted,
    /// The sink's Soft_Reset could not be sent or got no GoodCRC; or it was
    /// discarded for a message of the source that is no Soft_Reset.
    SoftResetNotAcknowledged,
    /// The Accept of the source's Soft_Reset could not be sent or got no
    /// GoodCRC.
    AcceptNotAcknowledged,
    /// Source_Capabilities in EPR Mode that the sink did not ask for
    /// (7.30.5).
    SprCapsInEprMode,
    /// EPR_Source_Capabilities with an EPR PDO in positions 1 to 7
    /// (7.30.7.3).
    EprPdoInSprPosition,
    /// The source's EPR Mode Exit came in an EPR contract (7.30.7.3).
    EprExitInEprContract,
    /// No EPR_Keep_Alive_Ack within SenderResponseTimer (9.2.4.11).
    NoKeepAliveAck,
    /// A Reject in EPR Mode before an EPR contract (9.2.4.5).
    EprRejected,
    /// VconnOnTimer: no PS_RDY of the new VCONN source within
    /// tVconnSourceTimeout of the Accept (9.2.21.5).
    VconnSwapNoPsRdy,
    /// A cable plug acknowledged our Soft_Reset but sent no Accept
    /// (PE_UFP_VCS_CBL_Send_Soft_Reset, 9.2.26.2.4).
    CableSoftResetNotAccepted,
}
