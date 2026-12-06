//! The sink policy engine (9.2.4): one attach session after the other, each
//! from the source's capabilities to a contract and back, in EPR Mode
//! (7.30, 9.2.26.3) when `Sink::with_epr` turned it on.

use embassy_futures::select::{Either3, select3};
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_time::{Duration, Instant, Timer, with_timeout};

use super::config::{SinkConfig, SinkConfigError};
#[cfg(feature = "experimental-epr")]
use super::epr::{self, EprCaps, SinkEpr};
use super::link::{
    SinkEvent, SinkHardResetReason, SinkLink, SinkQuery, SinkState, SinkStatus, SourceAnswers,
};
use super::policy::{self, Choice, SinkContract, SourceCaps, Want};
use super::power::{SinkDraw, SinkPower};
use crate::answer;
use crate::battery;
use crate::message::Message;
use crate::message::blocks::ManufacturerInfoTarget;
#[cfg(feature = "experimental-epr")]
use crate::message::blocks::{ExtendedControl, ExtendedControlType};
use crate::message::header::{
    ControlType, DataType, ExtendedType, MessageType, Sender, SpecRevision,
};
use crate::message::objects::{Alert, BistMode, Revision, alert};
#[cfg(feature = "experimental-epr")]
use crate::message::objects::{EprMode, EprModeAction};
#[cfg(feature = "experimental-epr")]
use crate::message::pdo::SourcePdo;
use crate::phy::CcLine;
#[cfg(any(feature = "experimental-epr", feature = "sink-cable"))]
use crate::port::AmsStep;
#[cfg(feature = "experimental-epr")]
use crate::port::ExtendedSent;
use crate::port::{PortHandle, ReceiveError, RpCurrent, SendError, SinkRole, VbusLevel};
use crate::queue::{update, update_from};
use crate::spec::{
    self, CHUNKING_NOT_SUPPORTED, IDLE_WAIT, N_HARD_RESET_COUNT, QUEUED, SENDER_RESPONSE,
};
#[cfg(feature = "sink-cable")]
use crate::spec::{CABLE_STATUS_POLL, VCONN_SOURCE_TIMEOUT, VCONN_STABLE, VDM_BUSY};

/// How long the sink waits for Source_Capabilities after VBUS before it sends
/// Hard Reset: SinkWaitCapTimer, tTypeCSinkWaitCap (310-620 ms, nominal 465
/// ms, 7.31.3.2).
const SINK_WAIT_CAP: Duration = Duration::from_millis(465);
/// How long the source has from the Accept to the PS_RDY in SPR:
/// PSTransitionTimer, tPSTransition (450-550 ms, nominal 500 ms, Table 7.9).
const PS_TRANSITION: Duration = Duration::from_millis(500);
/// How long the source has from the Accept to the PS_RDY in EPR Mode:
/// tPSTransition (830-1020 ms, nominal 925 ms, Table 7.9).
#[cfg(feature = "experimental-epr")]
const PS_TRANSITION_EPR: Duration = Duration::from_millis(925);
/// How long the source has from the GoodCRC of EPR_Mode (Enter) to Enter
/// Succeeded: SinkEPREnterTimer, tEnterEPR (450-550 ms, nominal 500 ms,
/// 7.31.18.1).
#[cfg(feature = "experimental-epr")]
const ENTER_EPR: Duration = Duration::from_millis(500);
/// How long the sink waits without a message in EPR Mode and Ready before it
/// sends EPR_Keep_Alive: SinkEPRKeepAliveTimer, tSinkEPRKeepAlive (250-500 ms,
/// nominal 375 ms, 7.31.18.2).
#[cfg(feature = "experimental-epr")]
const SINK_EPR_KEEP_ALIVE: Duration = Duration::from_millis(375);
/// How long the sink waits before it tries the EPR Mode entry again after
/// Enter Failed with "Source unable" (0x04), which "May retry" (Table 6.28).
#[cfg(feature = "experimental-epr")]
const EPR_RETRY: Duration = Duration::from_secs(10);
/// How many times an attach the sink tries the entry again after "Source
/// unable".
#[cfg(feature = "experimental-epr")]
const EPR_RETRIES: u32 = 3;
/// How long after a Wait the sink sends the Request again: SinkRequestTimer,
/// tSinkRequest (at least 100 ms, Table 7.9).
const SINK_REQUEST: Duration = Duration::from_millis(100);
/// The period of the Request that keeps a PPS contract alive:
/// SinkPPSPeriodicTimer (7.31.16.1). tPPSRequest is 10 s at most; the 2 s
/// that 8 s leaves are room for an AMS of the source.
const PPS_REQUEST: Duration = Duration::from_secs(8);
/// How long the sink waits for VBUS to go down in a Hard Reset. The Hard
/// Reset takes VBUS to vSafe0V (tPSHardReset + tSafe0V, 685 ms at most), then
/// back to vSafe5V (tSrcRecover + tSrcTurnOn, 1.275 s at most). The way down
/// is waited for this long; the way up until VBUS is back or the port, past
/// its own Hard Reset window, reports the source gone.
const VBUS_OFF_TIMEOUT: Duration = Duration::from_millis(1000);
/// How long the sink waits for the whole Hard Reset cycle when the port gives
/// no VBUS reading, or VBUS stays between the levels: the way down and the
/// way up of `VBUS_OFF_TIMEOUT`, 1960 ms.
const HARD_RESET_BLIND: Duration = Duration::from_millis(spec::HARD_RESET_CYCLE_MAX_MS);
/// `HARD_RESET_BLIND` after a Hard Reset in EPR Mode, with the EPR
/// tSrcRecover: 2385 ms.
#[cfg(feature = "experimental-epr")]
const HARD_RESET_BLIND_EPR: Duration = Duration::from_millis(spec::HARD_RESET_CYCLE_EPR_MAX_MS);
/// How long the transition to default waits for a message between two
/// readings of VBUS.
const VBUS_POLL: Duration = Duration::from_millis(20);
/// How long after a Wait the sink waits before it sends VCONN_Swap again:
/// tVconnSwapWait (at least 100 ms).
#[cfg(feature = "sink-cable")]
const VCONN_SWAP_WAIT: Duration = Duration::from_millis(100);
/// How long after handing VCONN to the source the next VCONN_Swap of ours
/// waits: tVconnSwapDelayUFP (at least 500 ms, 7.31.4.6). It counts from a
/// moment a little before the end of our GoodCRC, hence 505 ms.
#[cfg(feature = "sink-cable")]
const VCONN_SWAP_DELAY_UFP: Duration = Duration::from_millis(505);

/// The Port Power Role and Port Data Role in the header of every message the
/// sink sends: Sink and UFP.
const SENDER: Sender = Sender::SINK_UFP;

/// The sink policy engine of one port. Build it with `Sink::new` and drive it
/// with `Sink::run`, which never returns. Downstream talks to it through the
/// `SinkLink`.
pub struct Sink<'a, M: RawMutex, W: SinkPower> {
    /// Where the events and the status go, and where a new `Want` comes from.
    link: &'a SinkLink<M>,
    /// The port: PD messages, VBUS and VCONN.
    port: PortHandle<'a, M, SinkRole>,
    /// The board's load, which follows the contract.
    power: W,
    /// The validated config.
    config: SinkConfig,
    /// The EPR config. It is `None` unless `Sink::with_epr` was called.
    #[cfg(feature = "experimental-epr")]
    epr: Option<SinkEpr>,
    /// Downstream allows EPR Mode (`SinkLink::allow_epr`).
    #[cfg(feature = "experimental-epr")]
    epr_allowed: bool,
    /// What downstream asked for with `SinkLink::request_vconn`. It is `None`
    /// until downstream asks.
    #[cfg(feature = "sink-cable")]
    vconn_wish: Option<bool>,
    /// What the sink asks for: `config.want` until `SinkLink::want` says
    /// otherwise.
    want: Want,
}

impl<'a, M: RawMutex, W: SinkPower> Sink<'a, M, W> {
    /// An engine for `port`, reporting through `link` and driving the load
    /// through `power`. Asks for `config.want` until `SinkLink::want` says
    /// otherwise.
    ///
    /// # Errors
    ///
    /// The `SinkConfigError` of `SinkConfig::validate` when the config breaks
    /// the spec.
    pub fn new(
        link: &'a SinkLink<M>,
        port: PortHandle<'a, M, SinkRole>,
        power: W,
        config: SinkConfig,
    ) -> Result<Self, SinkConfigError> {
        config.validate()?;
        let want = config.want;
        Ok(Sink {
            link,
            port,
            power,
            config,
            #[cfg(feature = "experimental-epr")]
            epr: None,
            #[cfg(feature = "experimental-epr")]
            epr_allowed: true,
            #[cfg(feature = "sink-cable")]
            vconn_wish: None,
            want,
        })
    }

    /// The sink with EPR (feature `experimental-epr`, work in progress): EPR
    /// Capable in its RDOs, and EPR Mode entered by itself in an SPR
    /// contract with a source whose vSafe5V PDO carries EPR Capable (7.30.1).
    ///
    /// # Errors
    ///
    /// The error of `SinkEpr::validate`.
    #[cfg(feature = "experimental-epr")]
    pub fn with_epr(mut self, epr: SinkEpr) -> Result<Self, SinkConfigError> {
        epr.validate()?;
        self.epr = Some(epr);
        Ok(self)
    }

    /// Runs the engine forever, one attach session after the other: the load
    /// is held at Sink Standby until a source attaches, then the sink follows
    /// the Sink Port state machine (9.2.4) from its capabilities to a contract
    /// and back. Has to be polled for as long as the port is in use.
    pub async fn run(&mut self) -> ! {
        let mut published = SinkStatus::IDLE;
        self.link.publish(&published);
        loop {
            self.power.set(SinkDraw::Standby).await;
            // Beats while no partner is attached, as `SinkLink::heartbeat`
            // promises: `wait_attach` loses nothing when the timeout drops it.
            let attachment = loop {
                self.link.beat();
                if let Ok(attachment) = with_timeout(IDLE_WAIT, self.port.wait_attach()).await {
                    break attachment;
                }
            };
            let mut s = Session::new(attachment.line, attachment.rp);
            let mut state = State::Startup;
            #[cfg(feature = "experimental-epr")]
            let mut previous = state;
            loop {
                // A Hard Reset ends the contract as it starts, not when its
                // wait is over: the status says so meanwhile. A Soft Reset
                // keeps it (7.1.1).
                match state {
                    State::SoftReset | State::AcceptSoftReset => s.reset(false),
                    State::TransitionToDefault => s.reset(true),
                    _ => {}
                }
                let previous_state = published.state;
                if s.update_status(state, &mut published) {
                    self.publish(previous_state, &published);
                }
                // Rp is collision avoidance only in an Explicit Contract at
                // PD 3.x (5.2.2).
                let pd3 = s.revision.is_pd3();
                self.port
                    .set_collision_avoidance(s.contract.is_some() && pd3);
                if state == State::Detached {
                    break;
                }
                // SinkEPRKeepAliveTimer runs in Ready in EPR Mode (7.31.18.2),
                // from its entry and from every message.
                #[cfg(feature = "experimental-epr")]
                {
                    if state == State::Ready && previous != State::Ready {
                        s.epr_keep_alive = s.epr.then(|| Instant::now() + SINK_EPR_KEEP_ALIVE);
                    } else if state != State::Ready {
                        s.epr_keep_alive = None;
                    }
                    previous = state;
                }
                self.link.beat();
                state = self.step(&mut s, state).await;
            }
            // The questions were for the source that left.
            let dropped = self.link.drop_questions();
            for query in SinkQuery::ALL {
                if dropped & query.bit() != 0 {
                    self.link.report(SinkEvent::NotAnswered(query));
                }
            }
            if published != SinkStatus::IDLE {
                let previous_state = published.state;
                published = SinkStatus::IDLE;
                self.publish(previous_state, &published);
            }
        }
    }

    /// Publishes `status`, which changed, through the link, and reports its
    /// state as an event when that differs from `previous_state`.
    fn publish(&self, previous_state: SinkState, status: &SinkStatus) {
        if previous_state != status.state {
            self.link.report(SinkEvent::State(status.state));
        }
        self.link.publish(status);
    }

    /// Runs one state and returns the next.
    async fn step(&mut self, s: &mut Session, state: State) -> State {
        match state {
            // 9.2.4.1: the protocol layer starts over; vSafe5V is there
            // (the port attaches only with VBUS).
            State::Startup => match self.port.reset_protocol().await {
                Ok(()) => {
                    self.power.set(s.type_c()).await;
                    State::WaitCaps
                }
                Err(e) => on_send_error(e),
            },
            State::WaitCaps => self.wait_caps(s).await,
            State::Evaluate { ours } => {
                // A wish made while no contract was there counts from the
                // first Request on.
                if let Some(want) = self.link.want.try_take() {
                    self.want = want;
                }
                #[cfg(feature = "experimental-epr")]
                let choice = {
                    let epr_caps: &[SourcePdo] = if s.epr && self.epr_allowed {
                        &s.epr_caps
                    } else {
                        &[]
                    };
                    let epr_capable = self.epr.is_some();
                    let mut choice =
                        policy::choose_in(&s.caps, epr_caps, &self.want, &self.config, epr_capable);
                    if let Some(choice) = &mut choice {
                        choice.contract.epr = s.epr;
                    }
                    choice
                };
                #[cfg(not(feature = "experimental-epr"))]
                let choice = policy::choose(&s.caps, &self.want, &self.config);
                match choice {
                    Some(choice) => {
                        s.choice = Some(choice);
                        State::SelectCapability { ours }
                    }
                    None if s.invalid_caps_resets <= N_HARD_RESET_COUNT => {
                        s.invalid_caps_resets += 1;
                        hard_reset(self.link, SinkHardResetReason::InvalidCaps)
                    }
                    // Type-C current only; the next caps get another look.
                    None => State::NoPd,
                }
            }
            State::SelectCapability { ours } => self.select_capability(s, ours).await,
            State::TransitionSink => self.transition_sink(s).await,
            State::Ready => self.ready(s).await,
            State::SoftReset => self.soft_reset(s).await,
            State::AcceptSoftReset => {
                let accepted = match self.port.reset_protocol().await {
                    Ok(()) => {
                        self.port
                            .send(Message::control_unchecked(
                                ControlType::Accept,
                                SENDER,
                                s.revision,
                            ))
                            .await
                    }
                    Err(e) => Err(e),
                };
                match accepted {
                    Ok(()) => State::WaitCaps,
                    Err(SendError::NotAttached) => State::Detached,
                    Err(SendError::HardReset) => State::TransitionToDefault,
                    Err(_) => hard_reset(self.link, SinkHardResetReason::AcceptNotAcknowledged),
                }
            }
            State::HardReset => {
                s.hard_reset_count += 1;
                match self.port.hard_reset().await {
                    Err(SendError::NotAttached) => State::Detached,
                    _ => State::TransitionToDefault,
                }
            }
            State::TransitionToDefault => self.transition_to_default(s).await,
            State::Query(query) => self.query(s, query).await,
            // PE_SNK_Send_Sink_Alert (9.2.8.3.1): Battery Status Change for
            // the batteries that changed.
            State::Alert => {
                let alert = battery::alert(s.battery_changes);
                let message = alert.message_unchecked(SENDER, s.revision);
                match self.port.send_first(message).await {
                    Ok(()) => {
                        s.battery_changes = 0;
                        State::Ready
                    }
                    // The source's message came first: Ready handles it, then
                    // the Alert goes again.
                    Err(SendError::Discarded) => State::Ready,
                    Err(e) => on_send_error(e),
                }
            }
            // PE_BIST_Carrier_Mode, then PE_SNK_Transition_to_default
            // (9.2.26.4.1.1): the source cycles VBUS as after a Hard Reset.
            State::BistCarrier => match self.port.bist_carrier().await {
                Ok(()) => State::TransitionToDefault,
                Err(e) => on_send_error(e),
            },
            // PE_BIST_Test_Data (9.2.26.4.2.1): GoodCRC for every message,
            // nothing else, until the tester's Hard Reset.
            State::BistTestData => match self.port.receive(IDLE_WAIT).await {
                Ok(_) | Err(ReceiveError::Timeout) => State::BistTestData,
                Err(ReceiveError::HardReset) => State::TransitionToDefault,
                Err(ReceiveError::Detached) => State::Detached,
            },
            #[cfg(feature = "experimental-epr")]
            State::EprEntry => self.epr_entry(s).await,
            #[cfg(feature = "experimental-epr")]
            State::EprKeepAlive => self.epr_keep_alive(s).await,
            #[cfg(feature = "experimental-epr")]
            State::EprExit => self.epr_exit(s).await,
            #[cfg(feature = "sink-cable")]
            State::VconnSwap { ours } => self.vconn_swap(s, ours).await,
            #[cfg(feature = "sink-cable")]
            State::Cable => self.cable(s).await,
            // Type-C current only; a source that starts PD later still gets
            // an answer.
            State::NoPd => match self.port.receive(IDLE_WAIT).await {
                Ok(m) if m.is(DataType::SourceCapabilities) && !s.in_epr() => {
                    self.caps_received(s, &m)
                }
                Ok(_) | Err(ReceiveError::Timeout) => State::NoPd,
                Err(ReceiveError::HardReset) => State::TransitionToDefault,
                Err(ReceiveError::Detached) => State::Detached,
            },
            State::Detached => State::Detached,
        }
    }

    /// Takes a Source_Capabilities message `m` into the session: keeps its
    /// PDOs, clears HardResetCounter (9.2.4.4) and returns the Evaluate state
    /// for the source's caps.
    fn caps_received(&mut self, s: &mut Session, m: &Message) -> State {
        s.heard(m);
        s.caps = policy::source_caps(m);
        s.hard_reset_count = 0;
        // VBUS is back: the next Hard Reset starts from this mode.
        #[cfg(feature = "experimental-epr")]
        {
            s.epr_hard_reset = false;
        }
        State::Evaluate { ours: false }
    }

    #[cfg(feature = "experimental-epr")]
    /// Handles an EPR_Source_Capabilities whose chunk 0 is `first`: the rest
    /// is fetched, then in EPR Mode the caps are evaluated (9.2.4.3), in SPR
    /// Mode they are only information (7.30.8).
    /// Returns `None` in SPR Mode, or if the fetch ended without the whole
    /// block; a message that broke into it is a Protocol Error (9.2.5.2).
    async fn epr_caps_received(&mut self, s: &mut Session, first: Message) -> Option<State> {
        let fetched = self.port.fetch_chunks(first, SENDER, s.revision).await;
        let (message, chunks) = match fetched {
            Ok(fetched) => fetched,
            Err(e) => return Some(on_receive_error(e, self.link)),
        };
        let Some(chunks) = chunks.filter(|chunks| chunks.is_complete()) else {
            if message.is(ExtendedType::EprSourceCapabilities) {
                return None;
            }
            s.heard(&message);
            return Some(broken_ams(&message));
        };
        if !s.epr {
            return None;
        }
        let Some((caps, epr_caps)) = epr::source_caps(chunks.data()) else {
            return Some(hard_reset(
                self.link,
                SinkHardResetReason::EprPdoInSprPosition,
            ));
        };
        s.caps = caps;
        s.epr_caps = epr_caps;
        s.hard_reset_count = 0;
        Some(State::Evaluate { ours: false })
    }

    /// PE_SNK_Wait_for_Capabilities (9.2.4.3): waits `SINK_WAIT_CAP` for
    /// Source_Capabilities. After that a Hard Reset follows while
    /// HardResetCounter allows it, else the sink takes the source for one
    /// without PD. Another message on the way is a Protocol Error.
    async fn wait_caps(&mut self, s: &mut Session) -> State {
        let deadline = Instant::now() + SINK_WAIT_CAP;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            match self.port.receive(left).await {
                // 7.30.5: in EPR Mode only EPR caps.
                Ok(m) if m.is(DataType::SourceCapabilities) && s.in_epr() => {
                    return hard_reset(self.link, SinkHardResetReason::SprCapsInEprMode);
                }
                Ok(m) if m.is(DataType::SourceCapabilities) => {
                    return self.caps_received(s, &m);
                }
                #[cfg(feature = "experimental-epr")]
                Ok(m) if m.is(ExtendedType::EprSourceCapabilities) && s.epr => {
                    s.heard(&m);
                    if let Some(state) = self.epr_caps_received(s, m).await {
                        return state;
                    }
                }
                Ok(m) if m.is(ControlType::SoftReset) => return State::AcceptSoftReset,
                // Ping is deprecated and asks for nothing (6.3.5).
                Ok(m) if m.is(ControlType::Ping) => {}
                // Anything else before the caps is a Protocol Error
                // (9.2.5.2.1), as for the source (9.2.5.1); unanswered, the
                // source would wait its SenderResponseTimer out.
                Ok(_) => return State::SoftReset,
                Err(ReceiveError::Timeout) if s.hard_reset_count <= N_HARD_RESET_COUNT => {
                    return hard_reset(self.link, SinkHardResetReason::NoCaps);
                }
                Err(ReceiveError::Timeout) => return State::NoPd,
                Err(e) => return on_receive_error(e, self.link),
            }
        }
    }

    /// PE_SNK_Select_Capability (9.2.4.5): sends the Request of `s.choice`, as
    /// the first message of an AMS if `ours`, and takes the source's answer.
    /// Accept leads to the transition; Reject and Wait lead back to Ready, or
    /// to WaitCaps without a contract.
    async fn select_capability(&mut self, s: &mut Session, ours: bool) -> State {
        let Some(choice) = s.choice else {
            return State::Ready;
        };
        // This Request is the one a discard or a Wait left pending.
        s.request_again = None;
        s.request_pending = false;
        let request = s.request_message(&choice);
        let sent = if ours {
            self.port.send_first(request).await
        } else {
            self.port.send(request).await
        };
        match sent {
            Ok(()) => {}
            Err(SendError::Discarded) if ours => return self.first_discarded(s).await,
            Err(e) => return on_send_error(e),
        }
        match self.port.receive(SENDER_RESPONSE).await {
            Ok(m) if m.is(ControlType::Accept) => {
                let rp = s.rp.unwrap_or(RpCurrent::Default);
                if let Some(draw) =
                    policy::draw_on_accept(s.contract.as_ref(), rp, &choice.contract)
                {
                    self.power.set(draw).await;
                }
                State::TransitionSink
            }
            Ok(m) if m.is(ControlType::Reject) => {
                self.link.report(SinkEvent::Rejected);
                s.choice = None;
                // 9.2.4.5: in EPR Mode only an EPR contract stands a Reject.
                if s.in_epr() && s.contract.is_some_and(|contract| !contract.epr) {
                    return hard_reset(self.link, SinkHardResetReason::EprRejected);
                }
                if s.contract.is_some() {
                    State::Ready
                } else {
                    State::WaitCaps
                }
            }
            Ok(m) if m.is(ControlType::Wait) => {
                self.link.report(SinkEvent::Wait);
                if s.contract.is_some() {
                    s.request_again = Some(Instant::now() + SINK_REQUEST);
                    State::Ready
                } else {
                    s.choice = None;
                    State::WaitCaps
                }
            }
            Ok(m) => broken_ams(&m),
            Err(ReceiveError::Timeout) => hard_reset(self.link, SinkHardResetReason::NoAnswer),
            Err(e) => on_receive_error(e, self.link),
        }
    }

    /// PE_SNK_Transition_Sink (9.2.4.6): waits for PS_RDY for tPSTransition.
    /// Then the contract of the Request stands and the load follows it; any
    /// other message but a Soft_Reset is a Hard Reset.
    async fn transition_sink(&mut self, s: &mut Session) -> State {
        let Some(choice) = s.choice.take() else {
            return State::Ready;
        };
        let ps_transition = s.ps_transition();
        match self.port.receive(ps_transition).await {
            Ok(m) if m.is(ControlType::PsRdy) => {
                let contract = choice.contract;
                s.contract = Some(contract);
                s.pps_deadline = (contract.kind == policy::SinkContractKind::Pps)
                    .then(|| Instant::now() + PPS_REQUEST);
                self.power
                    .set(SinkDraw::Contract {
                        voltage: contract.voltage,
                        current: contract.current,
                    })
                    .await;
                State::Ready
            }
            // A Soft_Reset is answered in any state (9.2.5.2.2).
            Ok(m) if m.is(ControlType::SoftReset) => State::AcceptSoftReset,
            Ok(_) => hard_reset(self.link, SinkHardResetReason::TransitionError),
            Err(ReceiveError::Timeout) => hard_reset(self.link, SinkHardResetReason::NoPsRdy),
            Err(e) => on_receive_error(e, self.link),
        }
    }

    /// PE_SNK_Ready (9.2.4.7): a message already queued first; then what is
    /// due (EPR keep-alive, entry or exit, a VCONN Swap, the cable, a Request
    /// again); else it waits for a message, a new `Want` or a poke, until the
    /// nearest timer.
    async fn ready(&mut self, s: &mut Session) -> State {
        // The source's message first, as in the source's Ready.
        if self.port.event_waiting() {
            return match self.port.receive(QUEUED).await {
                Ok(m) => {
                    s.heard(&m);
                    self.ready_message(s, m).await
                }
                Err(ReceiveError::Timeout) => State::Ready,
                Err(e) => on_receive_error(e, self.link),
            };
        }
        let now = Instant::now();
        let due = |deadline: Option<Instant>| deadline.is_some_and(|at| at <= now);
        #[cfg(feature = "sink-cable")]
        if let Some(wish) = self.link.vconn.try_take() {
            self.vconn_wish = Some(wish);
            s.vconn_refused = false;
        }
        #[cfg(feature = "experimental-epr")]
        {
            if let Some(allowed) = self.link.epr_allowed.try_take() {
                self.epr_allowed = allowed;
                s.exit_negotiating = false;
            }
            if due(s.epr_keep_alive) {
                return State::EprKeepAlive;
            }
            if self.enters_epr(s, now) {
                return State::EprEntry;
            }
            if let Some(state) = self.leaves_epr(s) {
                return state;
            }
        }
        #[cfg(feature = "sink-cable")]
        if self.takes_vconn_swap(s, now) {
            return State::VconnSwap { ours: true };
        }
        #[cfg(feature = "sink-cable")]
        if s.vconn_source && due(s.cable_due) {
            return State::Cable;
        }
        if s.request_pending || due(s.request_again) || due(s.pps_deadline) {
            s.request_pending = false;
            s.request_again = None;
            if let Some(deadline) = &mut s.pps_deadline {
                *deadline = now + PPS_REQUEST;
            }
            return State::Evaluate { ours: true };
        }
        // A battery downstream declared changed (`SinkLink::set_battery`).
        let changes = self.link.batteries.take_changes();
        if changes != 0 && s.revision.is_pd3() {
            s.battery_changes |= changes;
        }
        if s.battery_changes != 0 {
            return State::Alert;
        }
        if let Some(query) = self.link.take_question() {
            return State::Query(query);
        }
        // The ones acted on only when other things allow (a retry, a swap,
        // the cable) wake only while ahead: past and held back, they would
        // turn the wait into a spin.
        let ahead = |deadline: Option<Instant>| deadline.filter(|&at| at > now);
        let timeout = [
            s.pps_deadline,
            s.request_again,
            s.keep_alive(),
            ahead(s.epr_retry()),
            ahead(s.vconn_swap_due()),
            ahead(s.cable_due()),
        ]
        .into_iter()
        .flatten()
        .map(|deadline| deadline.saturating_duration_since(now))
        .fold(IDLE_WAIT, Duration::min);
        let woken = match select3(
            self.port.receive(timeout),
            self.link.want.wait(),
            self.link.poke.wait(),
        )
        .await
        {
            Either3::First(received) => Woken::Port(received),
            Either3::Second(want) => Woken::Want(want),
            Either3::Third(()) => Woken::Poke,
        };
        match woken {
            Woken::Port(Ok(m)) => {
                s.heard(&m);
                self.ready_message(s, m).await
            }
            Woken::Port(Err(ReceiveError::Timeout)) => State::Ready,
            Woken::Port(Err(e)) => on_receive_error(e, self.link),
            Woken::Want(want) => {
                self.want = want;
                State::Evaluate { ours: true }
            }
            // Taken at the top of Ready.
            Woken::Poke => State::Ready,
        }
    }

    /// Asks the source `query` (`SinkLink::ask`) as an AMS of the sink and
    /// keeps its answer (PE_SNK_Get_PPS_Status 9.2.11.3, PE_SNK_Get_Status
    /// 9.2.11.1, PE_SNK_Get_Source_Info 9.2.10.1, PE_Get_Revision 9.2.16.1,
    /// PE_Get_Manufacturer_Info 9.2.14.1, PE_SNK_Get_Source_Cap 9.2.4.12):
    /// back to Ready on the answer or after tSenderResponse; caps go on to
    /// Evaluate. Another message of the source breaks the AMS (9.2.5.2).
    async fn query(&mut self, s: &mut Session, query: SinkQuery) -> State {
        let revision = s.revision;
        let control = |kind| Message::control_unchecked(kind, SENDER, revision);
        let message = match query {
            _ if !revision.is_pd3() => None,
            SinkQuery::SourceCapabilities if s.in_epr() => None,
            SinkQuery::PpsStatus => Some(control(ControlType::GetPpsStatus)),
            SinkQuery::Status => Some(control(ControlType::GetStatus)),
            SinkQuery::SourceCapabilitiesExtended => {
                Some(control(ControlType::GetSourceCapExtended))
            }
            SinkQuery::SourceInfo => Some(control(ControlType::GetSourceInfo)),
            SinkQuery::Revision => Some(control(ControlType::GetRevision)),
            // Target 0: the port (Table 6.56).
            SinkQuery::ManufacturerInfo => Some(Message::of_block_unchecked(
                &ManufacturerInfoTarget {
                    target: 0,
                    battery: 0,
                },
                SENDER,
                revision,
            )),
            SinkQuery::SourceCapabilities => Some(control(ControlType::GetSourceCap)),
        };
        let Some(message) = message else {
            self.link.report(SinkEvent::NotAnswered(query));
            return State::Ready;
        };
        match self.port.send_first(message).await {
            Ok(()) => {}
            // The source's message came first: Ready handles it, then the
            // question goes again.
            Err(SendError::Discarded) => {
                self.link.ask(query);
                return State::Ready;
            }
            Err(e) => {
                self.link.report(SinkEvent::NotAnswered(query));
                return on_send_error(e);
            }
        }
        let answer = match self.port.receive(SENDER_RESPONSE).await {
            Ok(m) => m,
            Err(ReceiveError::Timeout) => {
                self.link.report(SinkEvent::NotAnswered(query));
                return State::Ready;
            }
            Err(e) => {
                self.link.report(SinkEvent::NotAnswered(query));
                return on_receive_error(e, self.link);
            }
        };
        s.heard(&answer);
        if query == SinkQuery::SourceCapabilities && answer.is(DataType::SourceCapabilities) {
            self.link.report(SinkEvent::Answered(query));
            return self.caps_received(s, &answer);
        }
        if s.answers.take(query, &answer) {
            self.link.report(SinkEvent::Answered(query));
            return State::Ready;
        }
        self.link.report(SinkEvent::NotAnswered(query));
        if answer.is(ControlType::NotSupported) {
            State::Ready
        } else {
            broken_ams(&answer)
        }
    }

    /// Answers a message `m` from the source while nothing else is going on.
    async fn ready_message(&mut self, s: &mut Session, m: Message) -> State {
        let revision = s.revision;
        match m.message_type() {
            // 7.30.5: unasked for in EPR Mode.
            MessageType::Data(DataType::SourceCapabilities) if s.in_epr() => {
                return hard_reset(self.link, SinkHardResetReason::SprCapsInEprMode);
            }
            MessageType::Data(DataType::SourceCapabilities) => return self.caps_received(s, &m),
            #[cfg(feature = "experimental-epr")]
            MessageType::Extended(ExtendedType::EprSourceCapabilities) if self.epr.is_some() => {
                return self.epr_caps_received(s, m).await.unwrap_or(State::Ready);
            }
            #[cfg(feature = "experimental-epr")]
            MessageType::Data(DataType::EprMode) if self.epr.is_some() => {
                return self.epr_mode_message(s, &m);
            }
            MessageType::Control(ControlType::GetSinkCap) => {
                return self
                    .reply(policy::sink_capabilities(&self.config, revision))
                    .await;
            }
            MessageType::Control(ControlType::GetSinkCapExtended) => {
                let mut block = policy::sink_capabilities_extended(&self.config);
                block.battery_info = self.link.batteries.get().counts();
                #[cfg(feature = "experimental-epr")]
                if let Some(epr) = &self.epr {
                    block.epr_minimum_pdp = epr.pdp.minimum;
                    block.epr_operational_pdp = epr.pdp.operational;
                    block.epr_maximum_pdp = epr.pdp.maximum;
                }
                return self
                    .reply(Message::of_block_unchecked(&block, SENDER, revision))
                    .await;
            }
            MessageType::Control(ControlType::GetRevision) => {
                return self
                    .reply(Revision::IMPLEMENTED.message_unchecked(SENDER, revision))
                    .await;
            }
            MessageType::Control(ControlType::SoftReset) => return State::AcceptSoftReset,
            // Without `sink-cable` the sink never supplies VCONN: Not_Supported
            // at the end.
            #[cfg(feature = "sink-cable")]
            MessageType::Control(ControlType::VconnSwap) => {
                return State::VconnSwap { ours: false };
            }
            MessageType::Control(ControlType::Ping) => return State::Ready,
            // Told to downstream, not answered (9.2.7.2.2).
            MessageType::Control(ControlType::NotSupported) => {
                self.link.report(SinkEvent::NotSupportedReceived);
                return State::Ready;
            }
            // A sink under test at vSafe5V (9.2.26.4); anything else is
            // ignored.
            MessageType::Data(DataType::Bist) => {
                let at_5v = s.contract.is_some_and(|c| {
                    c.kind == policy::SinkContractKind::Fixed && c.voltage == spec::VSAFE_5V
                });
                return match BistMode::from_bits(m.object(0).unwrap_or(0)) {
                    BistMode::CarrierMode if at_5v => State::BistCarrier,
                    BistMode::TestData if at_5v => State::BistTestData,
                    _ => State::Ready,
                };
            }
            // The source tells of a change: Get_Status for any but a battery
            // one (7.14.1, Should), asked as downstream's questions are.
            MessageType::Data(DataType::Alert) => {
                let alerts = Alert::from_bits(m.object(0).unwrap_or(0)).type_of_alert;
                if alerts & !alert::BATTERY_STATUS_CHANGE != 0 {
                    self.link.ask(SinkQuery::Status);
                }
                return State::Ready;
            }
            _ => {}
        }
        if m.is_stray_chunk() {
            Timer::after(CHUNKING_NOT_SUPPORTED).await;
            return self
                .reply(Message::not_supported_unchecked(SENDER, revision))
                .await;
        }
        #[cfg(feature = "experimental-epr")]
        if let Some(control) = m.extended_control() {
            match control.kind {
                ExtendedControlType::EprGetSinkCap if let Some(epr) = &self.epr => {
                    let block = epr::sink_capabilities(&self.config, epr);
                    let sent = self
                        .port
                        .send_extended(
                            ExtendedType::EprSinkCapabilities,
                            &block,
                            SENDER,
                            revision,
                            AmsStep::Continue,
                        )
                        .await;
                    return match sent {
                        Ok(ExtendedSent::Sent) => State::Ready,
                        // The source broke the AMS after chunk 0 went
                        // through: a Protocol Error (9.2.5.2.1).
                        Ok(ExtendedSent::Interrupted(m)) => {
                            s.heard(&m);
                            broken_ams(&m)
                        }
                        Err(e) => on_send_error(e),
                    };
                }
                // A late answer.
                ExtendedControlType::EprKeepAliveAck => return State::Ready,
                _ => {}
            }
        }
        if m.is(ExtendedType::GetManufacturerInfo) {
            let request = m.extended_data().unwrap_or(&[]);
            let info = match self.link.batteries.get().manufacturer_info(request) {
                Some(battery) => battery,
                None => policy::manufacturer_info(request, &self.config),
            };
            return self
                .reply(Message::of_block_unchecked(&info, SENDER, revision))
                .await;
        }
        if m.is(DataType::VendorDefined) {
            return match policy::vdm_action(&m, &self.config, revision).message(SENDER, revision) {
                Some(answer) => self.reply(answer).await,
                None => State::Ready,
            };
        }
        if answer::out_of_place(&m) {
            return State::SoftReset;
        }
        // From the batteries downstream declared (`SinkLink::set_battery`).
        if let Some(answer) = self.link.batteries.get().answer(&m, SENDER, revision) {
            return self.reply(answer).await;
        }
        // No Status, no swaps, nothing else; no battery without
        // `set_battery`.
        self.reply(Message::not_supported_unchecked(SENDER, revision))
            .await
    }

    /// Sends `message` as an answer inside the source's AMS. Returns the Ready
    /// state once it is sent.
    async fn reply(&mut self, message: Message) -> State {
        match self.port.send(message).await {
            Ok(()) => State::Ready,
            Err(e) => on_send_error(e),
        }
    }

    /// PE_SNK_Send_Soft_Reset (9.2.5.2.1): sends Soft_Reset and waits for the
    /// Accept for `SENDER_RESPONSE`; without it a Hard Reset follows.
    async fn soft_reset(&mut self, s: &mut Session) -> State {
        let sent = match self.port.reset_protocol().await {
            Ok(()) => {
                self.port
                    .send_first(Message::control_unchecked(
                        ControlType::SoftReset,
                        SENDER,
                        s.revision,
                    ))
                    .await
            }
            Err(e) => Err(e),
        };
        match sent {
            Ok(()) => match self.port.receive(SENDER_RESPONSE).await {
                Ok(m) if m.is(ControlType::Accept) => State::WaitCaps,
                Ok(_) | Err(ReceiveError::Timeout) => {
                    hard_reset(self.link, SinkHardResetReason::SoftResetNotAccepted)
                }
                Err(e) => on_receive_error(e, self.link),
            },
            Err(SendError::NotAttached) => State::Detached,
            Err(SendError::HardReset) => State::TransitionToDefault,
            // The source's own Soft_Reset crossed ours: answer it.
            Err(SendError::Discarded) => match self.port.receive(QUEUED).await {
                Ok(m) if m.is(ControlType::SoftReset) => State::AcceptSoftReset,
                Ok(_) | Err(ReceiveError::Timeout) => {
                    hard_reset(self.link, SinkHardResetReason::SoftResetNotAcknowledged)
                }
                Err(e) => on_receive_error(e, self.link),
            },
            Err(_) => hard_reset(self.link, SinkHardResetReason::SoftResetNotAcknowledged),
        }
    }

    /// Handles a discarded Request of ours: the source's message came first
    /// (7.3). In a contract it is handled as in Ready and the Request goes
    /// again after; before one it is a Protocol Error, unless it is the
    /// source's own Soft_Reset (9.2.5.2).
    async fn first_discarded(&mut self, s: &mut Session) -> State {
        if s.contract.is_some() {
            s.request_pending = true;
            return State::Ready;
        }
        match self.port.receive(QUEUED).await {
            Ok(m) if m.is(ControlType::SoftReset) => State::AcceptSoftReset,
            Ok(m) if m.is(DataType::SourceCapabilities) => self.caps_received(s, &m),
            Ok(_) | Err(ReceiveError::Timeout) => State::SoftReset,
            Err(e) => on_receive_error(e, self.link),
        }
    }

    #[cfg(feature = "experimental-epr")]
    /// Whether the sink starts the EPR Mode entry now (7.30.1): configured for
    /// EPR, not tried in vain this attach, in an SPR contract at PD 3.x with a
    /// source whose vSafe5V PDO carries EPR Capable. The RDOs carry EPR Capable
    /// already.
    fn enters_epr(&self, s: &Session, now: Instant) -> bool {
        let source_epr = s
            .caps
            .first()
            .is_some_and(|pdo| matches!(pdo, SourcePdo::Fixed(fixed) if fixed.epr_capable));
        self.epr.is_some()
            && self.epr_allowed
            && !s.epr
            && !s.epr_failed
            && s.epr_retry_at.is_none_or(|at| at <= now)
            && s.contract.is_some()
            && s.revision.is_pd3()
            && source_epr
    }

    #[cfg(feature = "experimental-epr")]
    /// Decides what follows when downstream no longer allows EPR Mode
    /// (7.30.7.1): in an SPR contract the Exit goes out; in an EPR one an SPR
    /// PDO is asked for first, once, and the Exit follows from its contract.
    /// Returns `None` if there is nothing to do: EPR Mode is allowed or not in
    /// use, there is no contract, or the SPR PDO was asked for already.
    fn leaves_epr(&self, s: &mut Session) -> Option<State> {
        if self.epr_allowed || !s.epr {
            return None;
        }
        match s.contract {
            Some(contract) if contract.is_spr() => Some(State::EprExit),
            Some(_) if !s.exit_negotiating => {
                s.exit_negotiating = true;
                Some(State::Evaluate { ours: true })
            }
            _ => None,
        }
    }

    #[cfg(feature = "experimental-epr")]
    /// PE_SNK_Send_EPR_Mode_Exit (9.2.26.3.4): EPR_Mode (Exit), then EPR
    /// Mode is over and the source's Source_Capabilities follow within
    /// tFirstSourceCap; without them SinkWaitCapTimer ends in a Hard Reset
    /// (7.30.7.1 step 4).
    async fn epr_exit(&mut self, s: &mut Session) -> State {
        let exit = EprMode::action(EprModeAction::Exit).message_unchecked(SENDER, s.revision);
        match self.port.send_first(exit).await {
            Ok(()) => {
                s.epr = false;
                s.epr_caps.clear();
                s.exit_negotiating = false;
                self.link.report(SinkEvent::EprExited);
                State::WaitCaps
            }
            // The source's message came first: Ready handles it, then the
            // Exit goes again.
            Err(SendError::Discarded) => State::Ready,
            Err(e) => on_send_error(e),
        }
    }

    #[cfg(feature = "experimental-epr")]
    /// Handles the source's EPR_Mode message `m` in Ready: Exit ends EPR Mode
    /// in an SPR contract and is a Hard Reset in an EPR one (7.30.7); any other
    /// action is a Protocol Error.
    fn epr_mode_message(&self, s: &mut Session, m: &Message) -> State {
        match m.epr_mode().map(|mode| mode.action) {
            Some(EprModeAction::Exit) if s.epr => {
                if !s.contract.is_some_and(|contract| contract.is_spr()) {
                    return hard_reset(self.link, SinkHardResetReason::EprExitInEprContract);
                }
                // PE_SNK_EPR_Mode_Exit_Received: Source_Capabilities follow
                // within tFirstSourceCap, else SinkWaitCapTimer resets.
                s.epr = false;
                s.epr_caps.clear();
                self.link.report(SinkEvent::EprExited);
                State::WaitCaps
            }
            _ => State::SoftReset,
        }
    }

    #[cfg(feature = "experimental-epr")]
    /// Runs the Sink EPR Mode Entry (9.2.26.3.2): EPR_Mode (Enter) with the EPR
    /// Sink Operational PDP, Enter Acknowledged within SenderResponseTimer,
    /// Enter Succeeded within tEnterEPR of the GoodCRC; then the EPR caps.
    /// Anything else is a Soft Reset and the sink stays in SPR (9.2.5.2);
    /// a VCONN_Swap meanwhile is answered Not_Supported.
    async fn epr_entry(&mut self, s: &mut Session) -> State {
        s.epr_retry_at = None;
        let pdp = self.epr.as_ref().map_or(0, |epr| epr.pdp.operational);
        let enter = EprMode::enter(pdp).message_unchecked(SENDER, s.revision);
        match self.port.send_first(enter).await {
            Ok(()) => {}
            // The source's message came first: Ready handles it, then the
            // entry starts again (9.2.5.2, in a contract).
            Err(SendError::Discarded) => return State::Ready,
            Err(e) => return on_send_error(e),
        }
        let deadline = Instant::now() + ENTER_EPR;
        let mut acknowledged = false;
        loop {
            let wait = if acknowledged {
                deadline.saturating_duration_since(Instant::now())
            } else {
                SENDER_RESPONSE.min(deadline.saturating_duration_since(Instant::now()))
            };
            let m = match self.port.receive(wait).await {
                Ok(m) => m,
                Err(ReceiveError::Timeout) => return self.epr_entry_failed(s, None),
                Err(e) => return on_receive_error(e, self.link),
            };
            s.heard(&m);
            if m.is(ControlType::SoftReset) {
                return State::AcceptSoftReset;
            }
            // PE_VCS_Evaluate_Swap from PE_SNK_EPR_Mode_Wait_For_Response
            // and back (9.2.26.3.2.2).
            if m.is(ControlType::VconnSwap) {
                #[cfg(feature = "sink-cable")]
                if let Err(state) = self.answer_vconn_swap(s).await {
                    return state;
                }
                #[cfg(not(feature = "sink-cable"))]
                if let Err(e) = self
                    .port
                    .send(Message::not_supported_unchecked(SENDER, s.revision))
                    .await
                {
                    return on_send_error(e);
                }
                continue;
            }
            match m.epr_mode() {
                Some(mode) if mode.action == EprModeAction::EnterAcknowledged && !acknowledged => {
                    acknowledged = true;
                }
                Some(mode) if mode.action == EprModeAction::EnterSucceeded && acknowledged => {
                    s.epr = true;
                    self.link.report(SinkEvent::EprEntered);
                    return State::WaitCaps;
                }
                Some(mode) => return self.epr_entry_failed(s, mode.failure()),
                None => return self.epr_entry_failed(s, None),
            }
        }
    }

    #[cfg(feature = "experimental-epr")]
    /// Ends an EPR Mode entry that failed with `failure` (`None` for no answer
    /// or another message): reports it and goes to the Soft Reset. After
    /// "Source unable" the entry is scheduled again (Table 6.28) until
    /// `EPR_RETRIES` is used up; otherwise the sink stays in SPR.
    fn epr_entry_failed(
        &self,
        s: &mut Session,
        failure: Option<crate::message::objects::EprEnterFailure>,
    ) -> State {
        // Table 6.28: after "Source unable" the sink may try again.
        let unable = failure == Some(crate::message::objects::EprEnterFailure::SourceUnable);
        if unable && s.epr_retries < EPR_RETRIES {
            s.epr_retries += 1;
            s.epr_retry_at = Some(Instant::now() + EPR_RETRY);
        } else {
            s.epr_failed = true;
        }
        self.link.report(SinkEvent::EprEntryFailed(failure));
        State::SoftReset
    }

    #[cfg(feature = "experimental-epr")]
    /// PE_SNK_EPR_Keep_Alive (9.2.4.11): EPR_Keep_Alive, then its Ack
    /// within SenderResponseTimer, else Hard Reset.
    async fn epr_keep_alive(&mut self, s: &mut Session) -> State {
        let keep_alive = ExtendedControl::new(ExtendedControlType::EprKeepAlive);
        match self
            .port
            .send_first(keep_alive.message_unchecked(SENDER, s.revision))
            .await
        {
            Ok(()) => {}
            // The source spoke first: that is traffic, Ready handles it.
            Err(SendError::Discarded) => return State::Ready,
            Err(e) => return on_send_error(e),
        }
        match self.port.receive(SENDER_RESPONSE).await {
            Ok(m) if m.is_extended_control(ExtendedControlType::EprKeepAliveAck) => {
                s.heard(&m);
                State::Ready
            }
            Ok(m) => broken_ams(&m),
            Err(ReceiveError::Timeout) => {
                hard_reset(self.link, SinkHardResetReason::NoKeepAliveAck)
            }
            Err(e) => on_receive_error(e, self.link),
        }
    }

    #[cfg(feature = "sink-cable")]
    /// Whether a VCONN_Swap of ours is due: downstream wants the other VCONN
    /// role, the board can supply VCONN for taking it, a contract stands, and
    /// no refusal, Wait or tVconnSwapDelayUFP holds it back.
    fn takes_vconn_swap(&self, s: &Session, now: Instant) -> bool {
        let Some(wish) = self.vconn_wish else {
            return false;
        };
        wish != s.vconn_source
            && (!wish || self.port.can_supply_vconn())
            && s.contract.is_some()
            && !s.vconn_refused
            && s.vconn_swap_after.is_none_or(|at| at <= now)
    }

    #[cfg(feature = "sink-cable")]
    /// PE_VCS_Evaluate_Swap (9.2.21.2) for the source's VCONN_Swap: a board
    /// without VCONN answers Not_Supported; downstream's wish decides the rest.
    /// The VCONN source that wants to stay one answers Wait (it may not Reject,
    /// 7.13), a sink that does not want VCONN rejects, else Accept and the
    /// hand-over. Returns `Err` with the state for a Protocol Error, a Hard
    /// Reset or a detach.
    async fn answer_vconn_swap(&mut self, s: &mut Session) -> Result<(), State> {
        let answer = if !self.port.can_supply_vconn() {
            Message::not_supported_unchecked(SENDER, s.revision)
        } else if s.vconn_source && self.vconn_wish == Some(true) {
            Message::control_unchecked(ControlType::Wait, SENDER, s.revision)
        } else if !s.vconn_source && self.vconn_wish == Some(false) {
            Message::control_unchecked(ControlType::Reject, SENDER, s.revision)
        } else {
            Message::control_unchecked(ControlType::Accept, SENDER, s.revision)
        };
        let accepted = answer.is(ControlType::Accept);
        self.port.send(answer).await.map_err(on_send_error)?;
        if accepted {
            self.vconn_hand_over(s).await?;
        }
        Ok(())
    }

    #[cfg(feature = "sink-cable")]
    /// Hands VCONN over after the Accept of a VCONN Swap, either way (9.2.21.5
    /// to 9.2.21.8): as the VCONN source the new one's PS_RDY within
    /// tVconnSourceTimeout, then VCONN off; else VCONN on, then our PS_RDY.
    /// Returns `Err` with the state for a Protocol Error, a Hard Reset or a
    /// detach.
    async fn vconn_hand_over(&mut self, s: &mut Session) -> Result<(), State> {
        if s.vconn_source {
            match self.port.receive(VCONN_SOURCE_TIMEOUT).await {
                Ok(m) if m.is(ControlType::PsRdy) => s.heard(&m),
                Ok(m) => return Err(broken_ams(&m)),
                Err(ReceiveError::Timeout) => {
                    return Err(hard_reset(self.link, SinkHardResetReason::VconnSwapNoPsRdy));
                }
                Err(e) => return Err(on_receive_error(e, self.link)),
            }
            self.port.set_vconn(false).await.map_err(on_send_error)?;
            s.vconn_source = false;
            s.vconn_swap_after = Some(Instant::now() + VCONN_SWAP_DELAY_UFP);
        } else {
            self.port.set_vconn(true).await.map_err(on_send_error)?;
            s.vconn_source = true;
            s.cable_needs_soft_reset = true;
            s.cable_due = Some(Instant::now() + VCONN_STABLE);
            let ps_rdy = Message::control_unchecked(ControlType::PsRdy, SENDER, s.revision);
            self.port.send(ps_rdy).await.map_err(on_send_error)?;
        }
        self.link.report(SinkEvent::VconnSwapped {
            vconn_source: s.vconn_source,
        });
        Ok(())
    }

    #[cfg(feature = "sink-cable")]
    /// Runs a VCONN Swap (9.2.21): the source's, or ours (PE_VCS_Send_Swap,
    /// 9.2.21.1) as the first message of an AMS. Accept: the hand-over;
    /// Wait: again after tVconnSwapWait; Reject, Not_Supported or no answer:
    /// not again until downstream asks. This sink never forces VCONN on
    /// after Not_Supported: the source may be supplying it.
    async fn vconn_swap(&mut self, s: &mut Session, ours: bool) -> State {
        if !ours {
            return match self.answer_vconn_swap(s).await {
                Ok(()) => State::Ready,
                Err(state) => state,
            };
        }
        let swap = Message::control_unchecked(ControlType::VconnSwap, SENDER, s.revision);
        match self.port.send_first(swap).await {
            Ok(()) => {}
            // The source's message came first: Ready handles it, then the
            // swap goes again.
            Err(SendError::Discarded) => return State::Ready,
            Err(e) => return on_send_error(e),
        }
        match self.port.receive(SENDER_RESPONSE).await {
            Ok(m) if m.is(ControlType::Accept) => match self.vconn_hand_over(s).await {
                Ok(()) => State::Ready,
                Err(state) => state,
            },
            Ok(m) if m.is(ControlType::Wait) => {
                s.vconn_swap_after = Some(Instant::now() + VCONN_SWAP_WAIT);
                State::Ready
            }
            Ok(m) if m.is(ControlType::Reject) || m.is(ControlType::NotSupported) => {
                s.vconn_refused = true;
                State::Ready
            }
            Ok(m) => broken_ams(&m),
            Err(ReceiveError::Timeout) => {
                s.vconn_refused = true;
                State::Ready
            }
            Err(e) => on_receive_error(e, self.link),
        }
    }

    /// The sink as the VCONN source with the cable plugs (feature
    /// `sink-cable`), each as an AMS of ours at SinkTxOK (7.2, 9.2.21.2
    /// note): after taking VCONN their Soft Reset (8.6.1.2.1; GoodCRC
    /// without Accept is a Hard Reset, 9.2.26.2.4; no GoodCRC, no PD capable
    /// plug), Discover Identity on SOP' (never on SOP'', 8.7.1.2), then an
    /// active cable's Status on SOP' and SOP'' every 10 s. The source's
    /// message on the way is handled as in Ready.
    #[cfg(feature = "sink-cable")]
    async fn cable(&mut self, s: &mut Session) -> State {
        use crate::cable::{self, PlugAnswer, PlugReset};
        use crate::message::blocks::CableStatus;
        use crate::port::Sop;
        s.cable_due = None;
        if s.cable_silent {
            return State::Ready;
        }
        let far = s.cable_plug.is_some_and(|cable| cable.sop_double_prime);
        if s.cable_needs_soft_reset {
            for &sop in cable::plugs(far) {
                match cable::soft_reset(&mut self.port, sop).await {
                    Ok(PlugReset::Accepted) => {}
                    Ok(PlugReset::Silent) if sop == Sop::SopPrime => {
                        s.cable_silent = true;
                        return State::Ready;
                    }
                    Ok(PlugReset::Silent) => {}
                    Ok(PlugReset::NotAccepted) => {
                        return hard_reset(
                            self.link,
                            SinkHardResetReason::CableSoftResetNotAccepted,
                        );
                    }
                    Ok(PlugReset::Partner(m)) => return self.after_cable(s, m).await,
                    Err(e) => return on_send_error(e),
                }
            }
            s.cable_needs_soft_reset = false;
        }
        if s.cable_plug.is_none() {
            // A NAK can mean the plug wants the PD 2.0 VDM version: asked
            // once more with it, as the source does.
            for revision in [SpecRevision::V3, SpecRevision::V2] {
                let request = Message::discover_identity_unchecked(Sender::PortToCable, revision);
                match cable::ask(&mut self.port, Sop::SopPrime, request, AmsStep::Start).await {
                    Ok(PlugAnswer::Answer(ack)) => {
                        s.cable_plug = ack
                            .discovered_identity(Sop::SopPrime)
                            .and_then(|identity| identity.cable());
                        match s.cable_plug {
                            Some(cable) => {
                                self.link.report(SinkEvent::CableIdentified(cable));
                                if cable.active {
                                    s.cable_due = Some(Instant::now());
                                }
                                break;
                            }
                            None => {
                                s.cable_silent = true;
                                // tVDMBusy before the next request (7.31.11.4).
                                if cable::is_busy(&ack) {
                                    Timer::after(VDM_BUSY).await;
                                }
                            }
                        }
                    }
                    Ok(PlugAnswer::Silent | PlugAnswer::NoAnswer) => {
                        s.cable_silent = true;
                        break;
                    }
                    Ok(PlugAnswer::Partner(m)) => return self.after_cable(s, m).await,
                    Err(e) => return on_send_error(e),
                }
            }
            if s.cable_plug.is_some() {
                s.cable_silent = false;
            }
            return State::Ready;
        }
        if !s.cable_plug.is_some_and(|cable| cable.active) {
            return State::Ready;
        }
        for &sop in cable::plugs(far) {
            let request = Message::control_unchecked(
                ControlType::GetStatus,
                Sender::PortToCable,
                SpecRevision::V3,
            );
            match cable::ask(&mut self.port, sop, request, AmsStep::Start).await {
                Ok(PlugAnswer::Answer(m)) if m.is(ExtendedType::Status) => {
                    let status = CableStatus::parse(m.extended_data().unwrap_or(&[]));
                    self.link.report(SinkEvent::CableStatus {
                        sop,
                        temperature: status.temperature(),
                        thermal_shutdown: status.thermal_shutdown,
                    });
                }
                Ok(PlugAnswer::Answer(_) | PlugAnswer::Silent | PlugAnswer::NoAnswer) => {}
                Ok(PlugAnswer::Partner(m)) => return self.after_cable(s, m).await,
                Err(e) => return on_send_error(e),
            }
        }
        s.cable_due = Some(Instant::now() + CABLE_STATUS_POLL);
        State::Ready
    }

    /// Handles the source's message `m`, which broke into a talk with the
    /// cable, as in Ready (it waits in the queue when ours was discarded); the
    /// cable is asked again soon.
    #[cfg(feature = "sink-cable")]
    async fn after_cable(&mut self, s: &mut Session, m: Option<Message>) -> State {
        s.cable_due = Some(Instant::now() + SINK_REQUEST);
        match m {
            Some(m) => {
                s.heard(&m);
                self.ready_message(s, m).await
            }
            None => State::Ready,
        }
    }

    /// PE_SNK_Transition_to_default (9.2.4.9, with note 3 of 9.2.4): Sink
    /// Standby, then VBUS to vSafe0V and back to vSafe5V before the sink
    /// starts over. What is queued at the start belongs to the old contract.
    /// The source's caps mean vSafe5V is back whatever the port's last VBUS
    /// reading says (it reads VBUS only every detach poll): they are answered
    /// at once, within tReceiverResponse, not dropped with the old contract's
    /// messages.
    async fn transition_to_default(&mut self, s: &mut Session) -> State {
        self.power.set(SinkDraw::Standby).await;
        // 7.1.3: the port with Rd turns VCONN off, the source takes it.
        #[cfg(feature = "sink-cable")]
        if s.vconn_dropped {
            let _ = self.port.set_vconn(false).await;
            s.vconn_dropped = false;
            self.link.report(SinkEvent::VconnSwapped {
                vconn_source: false,
            });
        }
        if !self.port.drain_messages() {
            return State::Detached;
        }
        let started = Instant::now();
        let blind = s.hard_reset_blind();
        let mut vbus_went = false;
        loop {
            self.link.beat();
            match self.port.receive(VBUS_POLL).await {
                // vSafe5V is back: the Type-C current until the contract.
                Ok(m) if m.is(DataType::SourceCapabilities) => {
                    self.power.set(s.type_c()).await;
                    return self.caps_received(s, &m);
                }
                Ok(_) | Err(ReceiveError::Timeout) => {}
                // A Hard Reset again: the cycle starts over.
                Err(ReceiveError::HardReset) => return State::TransitionToDefault,
                Err(ReceiveError::Detached) => return State::Detached,
            }
            // Without a VBUS reading the sink waits the whole cycle out. A
            // source that keeps VBUS on is not resetting; the sink starts
            // over anyway once it has waited for the way down. One that
            // keeps VBUS off (cooling down, say) is gone for Type-C: the
            // port detaches once its window is over.
            match self.port.vbus_level() {
                Some(VbusLevel::Off) => vbus_went = true,
                Some(VbusLevel::Present) if vbus_went || started.elapsed() >= VBUS_OFF_TIMEOUT => {
                    break;
                }
                // No reading, or VBUS stuck between the levels: the whole
                // cycle is over by now either way.
                _ if started.elapsed() >= blind => break,
                _ => {}
            }
        }
        State::Startup
    }
}

/// The engine's states. Each is reported as a `SinkState` (`State::public`),
/// whose docs name the PE_SNK_* states of PD 3.2.
#[derive(Clone, Copy, PartialEq, Debug)]
enum State {
    Startup,
    WaitCaps,
    /// ours: the sink starts the AMS (a new Want, the PPS keep-alive, a
    /// retry after Wait); otherwise it answers the source's caps.
    Evaluate {
        ours: bool,
    },
    /// ours: the Request is the first message of an AMS of the sink, as in
    /// `Evaluate`.
    SelectCapability {
        ours: bool,
    },
    TransitionSink,
    Ready,
    SoftReset,
    AcceptSoftReset,
    HardReset,
    TransitionToDefault,
    /// A question of `SinkLink::ask` is out.
    Query(SinkQuery),
    Alert,
    BistCarrier,
    BistTestData,
    NoPd,
    Detached,
    #[cfg(feature = "experimental-epr")]
    EprEntry,
    #[cfg(feature = "experimental-epr")]
    EprKeepAlive,
    #[cfg(feature = "experimental-epr")]
    EprExit,
    /// ours: the sink sends VCONN_Swap; otherwise it answers the source's.
    #[cfg(feature = "sink-cable")]
    VconnSwap {
        ours: bool,
    },
    #[cfg(feature = "sink-cable")]
    Cable,
}

impl State {
    /// The `SinkState` this state is reported as.
    const fn public(self) -> SinkState {
        match self {
            State::Startup => SinkState::Startup,
            State::WaitCaps => SinkState::WaitCaps,
            State::Evaluate { .. } => SinkState::Evaluate,
            State::SelectCapability { .. } => SinkState::SelectCapability,
            State::TransitionSink => SinkState::TransitionSink,
            State::Ready => SinkState::Ready,
            State::SoftReset => SinkState::SoftReset,
            State::AcceptSoftReset => SinkState::AcceptSoftReset,
            State::HardReset => SinkState::HardReset,
            State::TransitionToDefault => SinkState::TransitionToDefault,
            State::Query(_) => SinkState::Query,
            State::Alert => SinkState::Alert,
            State::BistCarrier => SinkState::BistCarrier,
            State::BistTestData => SinkState::BistTestData,
            State::NoPd => SinkState::NoPd,
            State::Detached => SinkState::Detached,
            #[cfg(feature = "experimental-epr")]
            State::EprEntry => SinkState::EprEntry,
            #[cfg(feature = "experimental-epr")]
            State::EprKeepAlive => SinkState::EprKeepAlive,
            #[cfg(feature = "experimental-epr")]
            State::EprExit => SinkState::EprExit,
            #[cfg(feature = "sink-cable")]
            State::VconnSwap { .. } => SinkState::VconnSwap,
            #[cfg(feature = "sink-cable")]
            State::Cable => SinkState::Cable,
        }
    }
}

/// What ended Ready's wait.
enum Woken {
    /// The port's answer to the wait: a message, or why there is none.
    Port(Result<Message, ReceiveError>),
    /// Downstream sent a new `Want`.
    Want(Want),
    /// `SinkLink::allow_epr` or `request_vconn`.
    Poke,
}

/// Everything the engine knows between the states of one attach session.
struct Session {
    /// The CC line the source is on.
    line: CcLine,
    /// What the source's Rp offered at the attach. It is `None` if the port
    /// read no Rp.
    rp: Option<RpCurrent>,
    /// The PDOs of the source's last Source_Capabilities; in EPR Mode the SPR
    /// part of its last EPR_Source_Capabilities.
    caps: SourceCaps,
    /// The Explicit Contract. It is `None` before the first PS_RDY and after a
    /// Hard Reset (`Session::reset`); a Soft Reset keeps it.
    contract: Option<SinkContract>,
    /// The Request on its way, and its contract once accepted. It is `None`
    /// when no Request is on its way.
    choice: Option<Choice>,
    /// The Specification Revision of the session: the lowest the source has
    /// spoken (`Session::heard`), 3.0 until it speaks.
    revision: SpecRevision,
    /// The source's answers to `SinkLink::ask` in this attach.
    answers: SourceAnswers,
    /// The batteries of the next Alert's Battery Status Change, as
    /// `Batteries::take_changes` gives them.
    battery_changes: u8,
    /// HardResetCounter (9.2.4.8): Hard Resets since the last caps.
    hard_reset_count: u32,
    /// Hard Resets for caps with no vSafe5V Fixed PDO, this attach. The caps
    /// reset HardResetCounter (9.2.4.4), so it cannot end these.
    invalid_caps_resets: u32,
    /// SinkPPSPeriodicTimer, while the contract is PPS. It is `None`
    /// otherwise.
    pps_deadline: Option<Instant>,
    /// SinkRequestTimer: the Request again after a Wait. It is `None` when no
    /// Wait is pending.
    request_again: Option<Instant>,
    /// A Request of ours went nowhere (discarded): Ready sends it again.
    request_pending: bool,
    /// In EPR Mode, from Enter Succeeded to a Hard Reset, an EPR Mode Exit or
    /// the detach; a Soft Reset keeps it.
    #[cfg(feature = "experimental-epr")]
    epr: bool,
    /// The EPR PDOs of the last EPR_Source_Capabilities.
    #[cfg(feature = "experimental-epr")]
    epr_caps: EprCaps,
    /// The entry failed this attach: the sink stays in SPR.
    #[cfg(feature = "experimental-epr")]
    epr_failed: bool,
    /// A Hard Reset came in EPR Mode and no caps since: VBUS takes longer.
    #[cfg(feature = "experimental-epr")]
    epr_hard_reset: bool,
    /// SinkEPRKeepAliveTimer, while in EPR Mode and Ready. It is `None`
    /// otherwise.
    #[cfg(feature = "experimental-epr")]
    epr_keep_alive: Option<Instant>,
    /// When the next entry may start after "Source unable". It is `None` if no
    /// retry is pending.
    #[cfg(feature = "experimental-epr")]
    epr_retry_at: Option<Instant>,
    /// How many times the entry was tried again this attach, up to
    /// `EPR_RETRIES`.
    #[cfg(feature = "experimental-epr")]
    epr_retries: u32,
    /// Downstream asked to leave EPR Mode: an SPR contract is being asked
    /// for before the Exit (7.30.7.1).
    #[cfg(feature = "experimental-epr")]
    exit_negotiating: bool,
    /// The sink supplies VCONN, after a VCONN Swap; off again at a Hard
    /// Reset (7.1.3) and at the detach.
    #[cfg(feature = "sink-cable")]
    vconn_source: bool,
    /// No VCONN_Swap of ours before then: tVconnSwapWait after a Wait,
    /// tVconnSwapDelayUFP after handing VCONN away. It is `None` if nothing
    /// holds it back.
    #[cfg(feature = "sink-cable")]
    vconn_swap_after: Option<Instant>,
    /// The source refused our VCONN_Swap: no more until downstream asks
    /// again.
    #[cfg(feature = "sink-cable")]
    vconn_refused: bool,
    /// A Hard Reset ended our VCONN source role: the switch still goes off.
    #[cfg(feature = "sink-cable")]
    vconn_dropped: bool,
    /// We took VCONN in a VCONN Swap: the plugs get a Soft Reset before
    /// anything else (8.6.1.2.1).
    #[cfg(feature = "sink-cable")]
    cable_needs_soft_reset: bool,
    /// The time of the next talk with the cable plugs. It is `None` if none
    /// is planned.
    #[cfg(feature = "sink-cable")]
    cable_due: Option<Instant>,
    /// The cable from the plug's answer to Discover Identity. It is `None`
    /// until one came.
    #[cfg(feature = "sink-cable")]
    cable_plug: Option<crate::message::vdo::CableCapabilities>,
    /// A plug gave no GoodCRC: no PD capable plug, not asked again.
    #[cfg(feature = "sink-cable")]
    cable_silent: bool,
}

impl Session {
    /// The session at the attach on `line` with the Rp read then: no caps, no
    /// contract, revision 3.0.
    fn new(line: CcLine, rp: Option<RpCurrent>) -> Self {
        Session {
            line,
            rp,
            caps: SourceCaps::new(),
            contract: None,
            choice: None,
            revision: SpecRevision::V3,
            answers: SourceAnswers::NONE,
            battery_changes: 0,
            hard_reset_count: 0,
            invalid_caps_resets: 0,
            pps_deadline: None,
            request_again: None,
            request_pending: false,
            #[cfg(feature = "experimental-epr")]
            epr: false,
            #[cfg(feature = "experimental-epr")]
            epr_caps: EprCaps::new(),
            #[cfg(feature = "experimental-epr")]
            epr_failed: false,
            #[cfg(feature = "experimental-epr")]
            epr_hard_reset: false,
            #[cfg(feature = "experimental-epr")]
            epr_keep_alive: None,
            #[cfg(feature = "experimental-epr")]
            epr_retry_at: None,
            #[cfg(feature = "experimental-epr")]
            epr_retries: 0,
            #[cfg(feature = "experimental-epr")]
            exit_negotiating: false,
            #[cfg(feature = "sink-cable")]
            vconn_source: false,
            #[cfg(feature = "sink-cable")]
            vconn_swap_after: None,
            #[cfg(feature = "sink-cable")]
            vconn_refused: false,
            #[cfg(feature = "sink-cable")]
            vconn_dropped: false,
            #[cfg(feature = "sink-cable")]
            cable_needs_soft_reset: false,
            #[cfg(feature = "sink-cable")]
            cable_due: None,
            #[cfg(feature = "sink-cable")]
            cable_plug: None,
            #[cfg(feature = "sink-cable")]
            cable_silent: false,
        }
    }

    /// Takes the revision of a message of the source into the session: the
    /// lowest common revision, which everything sent uses once the source has
    /// spoken. Revision 1.0 is deprecated (6.1.3): 2.0 is the lowest spoken.
    /// It also restarts SinkEPRKeepAliveTimer while it runs (7.31.18.2).
    fn heard(&mut self, message: &Message) {
        self.revision = self.revision.common(message.header().spec_revision());
        #[cfg(feature = "experimental-epr")]
        if self.epr_keep_alive.is_some() {
            self.epr_keep_alive = Some(Instant::now() + SINK_EPR_KEEP_ALIVE);
        }
    }

    /// Whether the sink is in EPR Mode; `false` without the feature.
    fn in_epr(&self) -> bool {
        #[cfg(feature = "experimental-epr")]
        return self.epr;
        #[cfg(not(feature = "experimental-epr"))]
        false
    }

    /// The deadline of SinkEPRKeepAliveTimer. Returns `None` while it does not
    /// run, and always without the feature.
    fn keep_alive(&self) -> Option<Instant> {
        #[cfg(feature = "experimental-epr")]
        return self.epr_keep_alive;
        #[cfg(not(feature = "experimental-epr"))]
        None
    }

    /// The time from which the next VCONN_Swap of ours may go. Returns `None`
    /// if nothing holds it back, and always without `sink-cable`.
    fn vconn_swap_due(&self) -> Option<Instant> {
        #[cfg(feature = "sink-cable")]
        return self.vconn_swap_after;
        #[cfg(not(feature = "sink-cable"))]
        None
    }

    /// The time of the next talk with the cable plugs. Returns `None` if none
    /// is planned or the sink is not the VCONN source, and always without
    /// `sink-cable`.
    fn cable_due(&self) -> Option<Instant> {
        #[cfg(feature = "sink-cable")]
        return self.cable_due.filter(|_| self.vconn_source);
        #[cfg(not(feature = "sink-cable"))]
        None
    }

    /// The time from which the next entry after "Source unable" may start.
    /// Returns `None` if no retry is pending, and always without the feature.
    fn epr_retry(&self) -> Option<Instant> {
        #[cfg(feature = "experimental-epr")]
        return self.epr_retry_at;
        #[cfg(not(feature = "experimental-epr"))]
        None
    }

    /// How long the source has from the Accept to the PS_RDY: tPSTransition of
    /// the mode, SPR or EPR.
    fn ps_transition(&self) -> Duration {
        #[cfg(feature = "experimental-epr")]
        if self.epr {
            return PS_TRANSITION_EPR;
        }
        PS_TRANSITION
    }

    /// How long to wait for the whole Hard Reset cycle without a VBUS reading,
    /// longer after one in EPR Mode.
    fn hard_reset_blind(&self) -> Duration {
        #[cfg(feature = "experimental-epr")]
        if self.epr_hard_reset {
            return HARD_RESET_BLIND_EPR;
        }
        HARD_RESET_BLIND
    }

    /// Builds the message that sends `choice`: a Request, or in EPR Mode an
    /// EPR_Request with the PDO copy (7.30.3).
    fn request_message(&self, choice: &Choice) -> Message {
        #[cfg(feature = "experimental-epr")]
        if self.epr {
            return Message::epr_request_message_unchecked(
                &choice.request,
                choice.pdo,
                SENDER,
                self.revision,
            );
        }
        Message::data_unchecked(
            DataType::Request,
            SENDER,
            self.revision,
            &[choice.request.bits()],
        )
    }

    /// Brings `status` to what the engine shows in `state`, in place: the
    /// caps are copied only when they changed. Returns whether anything
    /// changed. Without `experimental-epr` the EPR caps stay empty, without
    /// `sink-cable` there is no VCONN and no cable plug.
    fn update_status(&self, state: State, status: &mut SinkStatus) -> bool {
        // Not `||`: every field is brought up to date.
        let changed = update(&mut status.attached, Some(self.line))
            | update(&mut status.rp, self.rp)
            | update_from(&mut status.caps, &self.caps)
            | update(&mut status.epr, self.in_epr())
            | update(&mut status.contract, self.contract)
            | update(&mut status.revision, Some(self.revision))
            | update_from(&mut status.source, &self.answers)
            | update(&mut status.state, state.public());
        #[cfg(feature = "experimental-epr")]
        let changed = changed | update_from(&mut status.epr_caps, &self.epr_caps);
        #[cfg(feature = "sink-cable")]
        let changed = changed
            | update(&mut status.vconn_source, self.vconn_source)
            | update(&mut status.cable_plug, self.cable_plug);
        changed
    }

    /// What the load draws before a contract: the USB Type-C current of the
    /// Rp, or the default one if the port read no Rp.
    fn type_c(&self) -> SinkDraw {
        SinkDraw::TypeC(self.rp.unwrap_or(RpCurrent::Default))
    }

    /// After a Hard Reset or a Soft Reset: the Request on its way and the
    /// timers are dropped. A Soft Reset keeps the Explicit Contract (7.1.1,
    /// 9.2.5.2: the load draws on as before, and the Reject of the next
    /// Request leads to Ready, 9.2.4.5) and the revision, which its own
    /// messages use; a Hard Reset drops both and starts over at 3.x.
    fn reset(&mut self, hard: bool) {
        self.choice = None;
        if hard {
            self.contract = None;
            self.revision = SpecRevision::V3;
            // 7.1.3: the port with Rd gives VCONN up; the switch goes off in
            // the transition to default.
            #[cfg(feature = "sink-cable")]
            {
                self.vconn_dropped |= self.vconn_source;
                self.vconn_source = false;
            }
            // 7.1.3.2: a Hard Reset exits EPR Mode. A second Hard Reset
            // before the caps comes back here with `epr` already off; the
            // source still runs its EPR recovery.
            #[cfg(feature = "experimental-epr")]
            {
                self.epr_hard_reset |= self.epr;
                self.epr = false;
                self.epr_caps.clear();
            }
        }
        #[cfg(feature = "experimental-epr")]
        {
            self.epr_keep_alive = None;
        }
        self.pps_deadline = None;
        self.request_again = None;
        self.request_pending = false;
    }
}

/// The state a failed receive leads to: a Hard Reset for no answer, the detach,
/// or the transition to default for a Hard Reset of the source.
fn on_receive_error(error: ReceiveError, link: &SinkLink<impl RawMutex>) -> State {
    match error {
        ReceiveError::Timeout => hard_reset(link, SinkHardResetReason::NoAnswer),
        ReceiveError::Detached => State::Detached,
        ReceiveError::HardReset => State::TransitionToDefault,
    }
}

/// The state after a message of the source that broke an AMS: a Protocol
/// Error (9.2.5.2), unless the message is a Soft_Reset, which is accepted.
fn broken_ams(message: &Message) -> State {
    if message.is(ControlType::SoftReset) {
        State::AcceptSoftReset
    } else {
        State::SoftReset
    }
}

/// The state a failed send leads to: the detach, the transition to default for
/// a Hard Reset of the source, or a Soft Reset for any other failure.
fn on_send_error(error: SendError) -> State {
    match error {
        SendError::NotAttached => State::Detached,
        SendError::HardReset => State::TransitionToDefault,
        SendError::Transmit
        | SendError::NoGoodCrc
        | SendError::UnsupportedSop
        | SendError::Discarded
        | SendError::NoChunkRequest
        // A message of the engine that fails the check is a bug; nothing went
        // out, and a Soft Reset starts over from a known state.
        | SendError::InvalidMessage => State::SoftReset,
    }
}

/// Reports a Hard Reset for `reason` and returns the Hard Reset state.
fn hard_reset(link: &SinkLink<impl RawMutex>, reason: SinkHardResetReason) -> State {
    link.report(SinkEvent::HardReset(reason));
    State::HardReset
}
