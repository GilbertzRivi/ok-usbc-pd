//! The source policy engine: one attach session after the other, each a run
//! of states from vSafe5V to a contract and back.
//!
//! It follows the Policy Engine Source Port state diagram (9.2.3) with the
//! SOP Soft Reset and Protocol Error handling (9.2.5.1), the timers of 7.31
//! and the counters of 7.32, and adds the cable discovery, the queries to a
//! PD 3.x sink after the first contract (`super::device`), Alerts, BIST and
//! the supervisor's faults and derating, EPR Mode (7.30, 9.2.26.3) and the
//! status of an active cable's plugs on SOP' and SOP''. Everything it does
//! shows in `SourceLink` as `SourceStatus` and `SourceEvent`.
//!
//! Gated by the `source` feature.

use embassy_futures::select::{Either, Either3, select, select3};
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_time::{Duration, Instant, Timer, with_timeout};

use super::config::{SourceConfig, SourceConfigError};
use super::device::{DeviceInfo, DeviceQueries, Query, Reply, apply_reply};
#[cfg(feature = "experimental-epr")]
use super::epr::{self, EprCaps, SourceEpr};
use super::link::{SourceEvent, SourceHardResetReason, SourceLink, SourceState, SourceStatus};
use super::policy::{
    self, Caps, DEFAULT_CURRENT, Health, SAFE_5V, SourceContract, SourceContractKind,
};
use crate::answer;
use crate::battery;
use crate::cable::{self, PlugAnswer, PlugReset};
use crate::message::blocks::{CableStatus, ManufacturerInfoTarget};
#[cfg(feature = "experimental-epr")]
use crate::message::blocks::{ExtendedControl, ExtendedControlType, epr_capabilities};
use crate::message::header::{
    ControlType, DataType, ExtendedType, MessageType, Sender, SpecRevision,
};
use crate::message::objects::{Alert, BistMode, Revision, alert};
#[cfg(feature = "experimental-epr")]
use crate::message::objects::{EprEnterFailure, EprMode, EprModeAction};
#[cfg(feature = "experimental-epr")]
use crate::message::pdo::SourcePdo;
use crate::message::rdo::Request;
use crate::message::vdo::CableCapabilities;
use crate::message::{MAX_OBJECTS, Message};
use crate::phy::CcLine;
#[cfg(feature = "experimental-epr")]
use crate::port::ExtendedSent;
use crate::port::{AmsStep, PortHandle, ReceiveError, SendError, Sop, SourceRole};
use crate::power::{
    FaultKind, PowerError, PowerHandle, PowerReport, PowerRequest, PowerState, ThermalState,
};
use crate::queue::{update, update_from};
use crate::spec::{
    self, CABLE_STATUS_POLL, CHUNKING_NOT_SUPPORTED, IDLE_WAIT, N_HARD_RESET_COUNT, QUEUED,
    SENDER_RESPONSE, VCONN_SOURCE_TIMEOUT, VCONN_STABLE, VDM_BUSY,
};
use crate::units::Milliamps;

/// SourceCapabilityTimer, tTypeCSendSourceCap (100-200 ms, 7.31.3.1): the
/// wait for the next Source_Capabilities after one that got no GoodCRC.
const SOURCE_CAP_INTERVAL: Duration = Duration::from_millis(150);
/// nCapsCount: Source_Capabilities without a GoodCRC before giving up on PD.
const N_CAPS_COUNT: u32 = 50;
/// tSrcTransition (25-35 ms): from Accept to the start of the voltage change.
const SRC_TRANSITION: Duration = Duration::from_millis(30);
/// tPSHardReset (25-35 ms, Table 7.9): from the Hard Reset until the engine
/// switches the supply off.
const PS_HARD_RESET: Duration = Duration::from_millis(30);
/// tSrcRecover in SPR Mode (0.66-1 s, Table 4.6): how long VBUS stays off
/// after a Hard Reset.
const SRC_RECOVER: Duration = Duration::from_millis(800);
/// How often tSrcRecover looks for a detach.
const RECOVER_POLL: Duration = Duration::from_millis(20);
/// tNoResponse (Table 7.9, 4.5-5.5 s): after a Hard Reset, how long the sink
/// has to acknowledge Source_Capabilities.
const NO_RESPONSE: Duration = Duration::from_secs(5);
/// tDiscoverIdentity (40-50 ms, Table 7.9): the wait before trying again
/// after no GoodCRC.
const DISCOVER_IDENTITY_INTERVAL: Duration = Duration::from_millis(45);
/// Discover Identity tries before the first caps: the first in PD 3.x, the
/// second in PD 2.0 for older e-markers. The spec allows up to
/// nDiscoverIdentityCount (20, Table 7.11); more would push the first
/// Source_Capabilities past the sink's tTypeCSinkWaitCap (310 ms).
const N_DISCOVER_IDENTITY_COUNT: u32 = 2;
/// SourcePPSCommTimer (tPPSTimeout 12-15 s, Table 7.9): a PPS sink has to
/// keep talking.
/// Any message that brings the source back to Ready restarts it; a Request
/// is the keep-alive when there is nothing else (7.31.16.2).
const PPS_TIMEOUT: Duration = Duration::from_secs(13);
/// An Alert for a change of Current Limit waits this long: pulling the plug
/// ends Current Limit first, and an Alert then goes into the open line,
/// followed by Soft_Reset and Hard Reset, before the port's detach check
/// (2 readings 50 ms apart) is through. Every message of the sink starts
/// the wait again (`Session::heard`).
const CURRENT_LIMIT_ALERT_HOLD: Duration = Duration::from_millis(250);

/// SourceEPRKeepAliveTimer (tSourceEPRKeepAlive 750-1000 ms, 7.31.18.3):
/// in EPR Mode the sink has to say something within it.
#[cfg(feature = "experimental-epr")]
const SOURCE_EPR_KEEP_ALIVE: Duration = Duration::from_millis(900);
/// tSrcRecover in EPR Mode (1.085-1.425 s, Table 4.6): the off time of VBUS
/// after a Hard Reset in EPR Mode.
const SRC_RECOVER_EPR: Duration = Duration::from_millis(1200);
/// tVconnSwapDelayDFP (at least 100 ms from the end of our GoodCRC to the
/// sink's PS_RDY, which the engine sees before that GoodCRC is through):
/// after handing VCONN to the sink, the next VCONN_Swap of ours waits this
/// long (7.31.4.5).
#[cfg(feature = "experimental-epr")]
const VCONN_SWAP_DELAY_DFP: Duration = Duration::from_millis(105);
/// What the caps offer while an active cable is hot: the current of a cable
/// that says nothing else.
const HOT_CABLE_CURRENT: Milliamps = spec::DEFAULT_CURRENT;

/// The Port Power Role and Port Data Role in the header of every message the
/// engine sends: a Source that is the DFP.
const SENDER: Sender = Sender::SOURCE_DFP;

/// The source policy engine of one port. Build it with `Source::new` and
/// drive it with `Source::run`. Two ports are two `Source` values; the engine
/// holds no statics.
pub struct Source<'a, M: RawMutex> {
    /// Where the engine publishes its status and events.
    link: &'a SourceLink<M>,
    /// The engine's way to the protocol layer: messages in and out.
    port: PortHandle<'a, M, SourceRole>,
    /// The engine's way to the supervisor: voltage requests, telemetry and
    /// reports.
    power: PowerHandle<'a, M>,
    /// The validated configuration.
    config: SourceConfig,
    /// What the source offers in EPR. It is `None` for an SPR source.
    #[cfg(feature = "experimental-epr")]
    epr: Option<SourceEpr>,
}

impl<'a, M: RawMutex> Source<'a, M> {
    /// The engine for one port: `link` is where it publishes, `port` and
    /// `power` are its handles to the protocol layer and the supervisor.
    ///
    /// # Errors
    ///
    /// Returns `Err` with the first error of `SourceConfig::validate`, and,
    /// once the supervisor is built and has given its supply range, with the
    /// error of `SourceConfig::fits`.
    pub fn new(
        link: &'a SourceLink<M>,
        port: PortHandle<'a, M, SourceRole>,
        power: PowerHandle<'a, M>,
        config: SourceConfig,
    ) -> Result<Self, SourceConfigError> {
        config.validate()?;
        if let Some(range) = power.range() {
            config.fits(&range)?;
        }
        Ok(Source {
            link,
            port,
            power,
            config,
            #[cfg(feature = "experimental-epr")]
            epr: None,
        })
    }

    /// The source with EPR (feature `experimental-epr`, work in progress):
    /// EPR Capable in its vSafe5V PDO, and EPR Mode when an EPR sink asks
    /// for it over an EPR cable (7.30.1).
    ///
    /// # Errors
    ///
    /// Returns `Err` with the error of `SourceEpr::validate` against the
    /// source's config, and, with the supervisor's supply range, of
    /// `SourceEpr::fits`.
    #[cfg(feature = "experimental-epr")]
    pub fn with_epr(mut self, epr: SourceEpr) -> Result<Self, SourceConfigError> {
        epr.validate(&self.config)?;
        if let Some(range) = self.power.range() {
            epr.fits(&range)?;
        }
        self.epr = Some(epr);
        Ok(self)
    }

    /// Runs the engine for as long as the future is polled: it waits for a
    /// sink to attach, runs the session from vSafe5V until the sink detaches
    /// (VBUS goes off), and waits for the next one. Never returns.
    pub async fn run(&mut self) -> ! {
        let mut published = SourceStatus::IDLE;
        self.link.publish(&published);
        loop {
            // Beats while no partner is attached, as `SourceLink::heartbeat`
            // promises: `wait_attach` loses nothing when the timeout drops it.
            let attachment = loop {
                self.link.beat();
                if let Ok(attachment) = with_timeout(IDLE_WAIT, self.port.wait_attach()).await {
                    break attachment;
                }
            };
            let mut s = Session::new(
                &self.config,
                attachment.line,
                attachment.ra,
                self.allowed_current(),
            );
            #[cfg(feature = "experimental-epr")]
            {
                s.epr_offer = self.epr.clone();
                s.offer(&self.config);
            }
            let mut state = match self.vsafe5v_on(&mut s).await {
                Ok(()) if attachment.ra => State::VconnOn,
                Ok(()) => State::SendCaps { ours: true },
                Err(state) => state,
            };
            #[cfg(feature = "experimental-epr")]
            let mut previous = state;
            loop {
                let previous_state = published.state;
                if s.update_status(state, &mut published) {
                    self.publish(previous_state, &published);
                }
                if state == State::Detached {
                    break;
                }
                // SourceEPRKeepAliveTimer runs in Ready in EPR Mode
                // (7.31.18.3), from its entry and from every message.
                #[cfg(feature = "experimental-epr")]
                {
                    if state == State::Ready && previous != State::Ready {
                        s.epr_keep_alive = s.epr.then(|| Instant::now() + SOURCE_EPR_KEEP_ALIVE);
                    } else if state != State::Ready {
                        s.epr_keep_alive = None;
                    }
                    previous = state;
                }
                self.link.beat();
                state = self.step(&mut s, state).await;
            }
            if published != SourceStatus::IDLE {
                let previous_state = published.state;
                published = SourceStatus::IDLE;
                self.publish(previous_state, &published);
            }
            let _ = self.power.set(PowerRequest::Off).await;
        }
    }

    /// Publishes `status`, which changed, and reports its state as an event
    /// when that differs from `previous_state`.
    fn publish(&self, previous_state: SourceState, status: &SourceStatus) {
        if previous_state != status.state {
            self.link.report(SourceEvent::State(status.state));
        }
        self.link.publish(status);
    }

    /// The power request for vSafe5V: 3 A (`DEFAULT_CURRENT`), or the config's
    /// maximum current if that is lower, within tSrcTurnOn.
    fn safe_5v(&self) -> PowerRequest {
        PowerRequest::Set {
            voltage: SAFE_5V,
            current: DEFAULT_CURRENT.min(self.config.max_current),
            pps: None,
            within: policy::SRC_TURN_ON,
        }
    }

    /// The supervisor's thermal derating; full power before its first
    /// reading.
    fn allowed_current(&self) -> Milliamps {
        self.power
            .telemetry()
            .map_or(self.config.max_current, |t| t.allowed_current)
    }

    /// Whether the supervisor reports the supply as overheated.
    fn overheated(&self) -> bool {
        self.power
            .telemetry()
            .is_some_and(|t| t.thermal == ThermalState::Overheated)
    }

    /// Runs `state` and returns the state that follows.
    async fn step(&mut self, s: &mut Session, state: State) -> State {
        match state {
            State::VconnOn => match self.port.set_vconn(true).await {
                Ok(()) => {
                    s.vconn_source = true;
                    Timer::after(VCONN_STABLE).await;
                    State::DiscoverCable { attempt: 0 }
                }
                // A Hard Reset that came while the request waited is the
                // sink's, not a detach: as `Detached` the engine would wait
                // for an attach that never comes, with VBUS off.
                Err(e) => on_send_error(e),
            },
            State::DiscoverCable { attempt } => self.discover_cable(s, attempt).await,
            State::SendCaps { ours } => self.send_caps(s, ours).await,
            State::WaitRequest => self.wait_request(s).await,
            State::Negotiate { rdo, pdo } => self.negotiate(s, rdo, pdo).await,
            State::TransitionSupply(contract) => self.transition_supply(s, contract).await,
            #[cfg(feature = "experimental-epr")]
            State::GiveCaps { epr } => self.give_caps(s, epr).await,
            #[cfg(feature = "experimental-epr")]
            State::EprEntry => self.epr_entry(s).await,
            State::CableStatus(sop) => self.cable_status(s, sop).await,
            State::VconnSwap => self.vconn_swap(s).await,
            State::WaitNewCaps => self.wait_new_caps(s).await,
            State::Ready => self.ready(s).await,
            State::Query(query) => self.query(s, query).await,
            State::Alert => self.alert(s).await,
            State::BistCarrier => self.bist_carrier(s).await,
            State::BistTestData => self.bist_test_data(s).await,
            State::SoftReset => self.soft_reset(s).await,
            State::AcceptSoftReset => self.accept_soft_reset(s).await,
            State::HardReset { by_sink } => self.run_hard_reset(s, by_sink).await,
            // Type-C Error Recovery: VBUS off, then the port opens the
            // termination and drops VCONN for 240 ms and reports a detach;
            // the outer loop waits for the sink to come back.
            State::ErrorRecovery => {
                let _ = self.power.set(PowerRequest::Off).await;
                let _ = self.port.error_recovery().await;
                State::Detached
            }
            State::Detached => State::Detached,
            State::NoPdSink => self.no_pd_sink(s).await,
            State::Cooling => self.cooling(s).await,
        }
    }

    /// Reads `m` as a Request or an EPR_Request: Negotiate for the one of the
    /// mode, a Hard Reset for the other (7.30.5, 9.2.3.9). Returns `None` for
    /// another message; an EPR_Request to an SPR source is no request either.
    fn request_state(&self, s: &Session, m: &Message) -> Option<State> {
        if m.is(DataType::Request) {
            return Some(if s.in_epr() {
                hard_reset(self.link, SourceHardResetReason::RequestInEprMode)
            } else {
                State::Negotiate {
                    rdo: m.object(0).unwrap_or(0),
                    pdo: None,
                }
            });
        }
        #[cfg(feature = "experimental-epr")]
        if m.is(DataType::EprRequest) && s.epr_offer.is_some() {
            return Some(if s.epr {
                State::Negotiate {
                    rdo: m.object(0).unwrap_or(0),
                    pdo: Some(m.object(1).unwrap_or(0)),
                }
            } else {
                hard_reset(self.link, SourceHardResetReason::EprRequestInSprMode)
            });
        }
        None
    }

    /// Waits SenderResponseTimer for the Request that follows the caps (the end
    /// of PE_SRC_Send_Capabilities, 9.2.3.3). No Request in time is a Hard
    /// Reset; a Soft_Reset is answered, and any other message gets a Soft_Reset
    /// of ours.
    async fn wait_request(&mut self, s: &mut Session) -> State {
        match self.port.receive(SENDER_RESPONSE).await {
            Ok(m) if let Some(state) = self.request_state(s, &m) => {
                s.heard(&self.config, &m);
                state
            }
            Ok(m) => broken_ams(&m),
            Err(ReceiveError::Timeout) => hard_reset(self.link, SourceHardResetReason::NoRequest),
            Err(e) => on_receive_error(e, self.link),
        }
    }

    /// Sends an Alert with the Type of Alert bits that are due
    /// (PE_SRC_Send_Source_Alert, 9.2.8.1.1), at once, held or not. The bits
    /// stay due if the send fails.
    async fn alert(&mut self, s: &mut Session) -> State {
        let type_of_alert = s.health.alert;
        let batteries = battery::alert(s.battery_changes);
        let alert = Alert {
            type_of_alert,
            ..batteries
        };
        s.health.alert = 0;
        s.battery_changes = 0;
        s.alert_hold = None;
        s.ams_open = true;
        match self
            .port
            .send_first(alert.message_unchecked(SENDER, s.revision))
            .await
        {
            Ok(()) => State::Ready,
            Err(e) => {
                s.health.alert |= type_of_alert;
                s.battery_changes |=
                    batteries.hot_swappable_batteries << 4 | batteries.fixed_batteries;
                match e {
                    SendError::Discarded => self.first_discarded(s).await,
                    e => on_send_error(e),
                }
            }
        }
    }

    /// Runs BIST Carrier Mode for tBISTContMode, then goes to the default
    /// level as PE_SRC_Transition_to_default (9.2.26.4.1.1): the port starts
    /// over as after a Hard Reset, VBUS goes off for tSrcRecover and comes
    /// back at vSafe5V, new caps. No Hard Reset Signaling goes out.
    async fn bist_carrier(&mut self, s: &mut Session) -> State {
        match self.port.bist_carrier().await {
            Ok(()) => self.run_hard_reset(s, true).await,
            Err(e) => on_send_error(e),
        }
    }

    /// Runs BIST Test Data mode: the port keeps answering with GoodCRC, nothing
    /// else goes out until the tester sends Hard Reset.
    async fn bist_test_data(&mut self, s: &mut Session) -> State {
        match select(self.port.receive(IDLE_WAIT), self.power.next_report()).await {
            Either::Second(PowerReport::Fault(kind)) => {
                s.health.fault(kind);
                hard_reset(self.link, SourceHardResetReason::SupplyFault)
            }
            Either::Second(_) => State::BistTestData,
            Either::First(Ok(_) | Err(ReceiveError::Timeout)) => State::BistTestData,
            Either::First(Err(e)) => on_receive_error(e, self.link),
        }
    }

    /// Answers the sink's Soft_Reset (PE_SRC_Soft_Reset, 9.2.5.1.2): the
    /// protocol layer is reset, Accept goes out, then the Source_Capabilities
    /// again.
    async fn accept_soft_reset(&mut self, s: &mut Session) -> State {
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
            Ok(()) => State::SendCaps { ours: true },
            Err(SendError::NotAttached) => State::Detached,
            Err(SendError::HardReset) => State::HardReset { by_sink: true },
            Err(_) => hard_reset(self.link, SourceHardResetReason::AcceptNotAcknowledged),
        }
    }

    /// Waits in `NoPdSink` for a detach or a Hard Reset from the sink. The
    /// first call after an AMS puts Rp back, and an overheated supply goes to
    /// `Cooling`.
    async fn no_pd_sink(&mut self, s: &mut Session) -> State {
        // A non-PD sink still has to see the 3 A Rp.
        if s.ams_open {
            s.ams_open = false;
            let _ = self.port.ams_done().await;
            return State::NoPdSink;
        }
        // The supervisor opened the switch under a non-PD sink too.
        if self.overheated() {
            return State::Cooling;
        }
        match self.port.receive(IDLE_WAIT).await {
            Err(ReceiveError::Detached) => State::Detached,
            Err(ReceiveError::HardReset) => State::HardReset { by_sink: true },
            _ => State::NoPdSink,
        }
    }

    /// Waits in `Cooling`: no VBUS, so nothing the sink says matters; once the
    /// supervisor allows power again the session starts over from vSafe5V.
    async fn cooling(&mut self, s: &mut Session) -> State {
        if self.overheated() {
            return match self.port.receive(IDLE_WAIT).await {
                Err(ReceiveError::Detached) => State::Detached,
                _ => State::Cooling,
            };
        }
        match self.vsafe5v_on(s).await {
            // A start from vSafe5V: no Hard Reset is waiting for an answer
            // (NoResponseTimer).
            Ok(()) => {
                s.no_response = None;
                if s.ra {
                    State::VconnOn
                } else {
                    State::SendCaps { ours: true }
                }
            }
            Err(state) => state,
        }
    }

    /// Takes the supervisor's derating into the session: it changed what the
    /// caps can offer, so the session gets new caps. Returns `true` when they
    /// changed.
    fn derated(&self, s: &mut Session) -> bool {
        let allowed = self.allowed_current();
        if s.derate == allowed {
            return false;
        }
        s.derate = allowed;
        s.offer(&self.config);
        true
    }

    /// Sends Discover Identity to the cable on SOP'
    /// (PE_SRC_VDM_Identity_Request, 9.2.26.2.5.1); `attempt` counts the tries
    /// (7.32.7). A NAK, or no GoodCRC or answer, is tried again in the PD 2.0
    /// VDM version, up to `N_DISCOVER_IDENTITY_COUNT` tries; then the first
    /// Source_Capabilities go out. Hard Reset Signaling from the sink, instead
    /// of the GoodCRC or the answer, is the sink's Hard Reset
    /// (PE_SRC_Hard_Reset_Received, 9.2.3.10).
    async fn discover_cable(&mut self, s: &mut Session, attempt: u32) -> State {
        let revision = if attempt == 0 {
            SpecRevision::V3
        } else {
            SpecRevision::V2
        };
        let retry = attempt + 1 < N_DISCOVER_IDENTITY_COUNT;
        s.ams_open = true;
        let request = Message::discover_identity_unchecked(Sender::PortToCable, revision);
        let next = State::DiscoverCable {
            attempt: attempt + 1,
        };
        // Before the first caps the sink has nothing to say: a message of
        // its own is dropped, as one that came during the wait always was.
        // Hard Reset Signaling instead of the plug's GoodCRC comes as
        // `SendError::HardReset`: the port took it and queues no event.
        match cable::ask(&mut self.port, Sop::SopPrime, request, AmsStep::Start).await {
            Ok(PlugAnswer::Answer(m)) => match m.cable_max_current() {
                // A NAK can mean the e-marker wants the PD 2.0 VDM version;
                // after a BUSY the request waits tVDMBusy (7.31.11.4).
                None if retry => {
                    if cable::is_busy(&m) {
                        Timer::after(VDM_BUSY).await;
                    }
                    next
                }
                max_current => {
                    self.cable_identified(s, &m);
                    s.cable = max_current;
                    s.offer(&self.config);
                    self.cable_discovered(max_current)
                }
            },
            Ok(PlugAnswer::NoAnswer | PlugAnswer::Partner(Some(_))) if retry => next,
            Ok(PlugAnswer::Silent | PlugAnswer::Partner(None)) if retry => {
                Timer::after(DISCOVER_IDENTITY_INTERVAL).await;
                next
            }
            Ok(_) => self.cable_discovered(None),
            Err(e) => on_send_error(e),
        }
    }

    /// Takes the cable plug's Discover Identity ACK into the session: passive
    /// or active, its ratings and its revision (6.4.12.3).
    fn cable_identified(&self, s: &mut Session, ack: &Message) {
        s.cable_revision = ack.header().spec_revision();
        s.cable_plug = ack
            .discovered_identity(Sop::SopPrime)
            .and_then(|identity| identity.cable());
        if let Some(cable) = s.cable_plug {
            self.link.report(SourceEvent::CableIdentified(cable));
        }
    }

    /// Reports the cable's VBUS current rating, `None` if it is unknown, and
    /// goes on to the Source_Capabilities.
    fn cable_discovered(&self, max_current: Option<Milliamps>) -> State {
        self.link.report(SourceEvent::CableDiscovered(max_current));
        State::SendCaps { ours: true }
    }

    /// Sends the caps (PE_SRC_Send_Capabilities, 9.2.3.3); the first ones wait
    /// until `first_caps_delay` after vSafe5V. `ours` is `false` for the answer
    /// to Get_Source_Cap. A GoodCRC goes on to `WaitRequest`. Without one, the
    /// caps go out again every SourceCapabilityTimer, until nCapsCount of them
    /// (7.32.6) or until tNoResponse after a Hard Reset has run out (7.31.5.4),
    /// which counts Hard Resets against nHardResetCount.
    async fn send_caps(&mut self, s: &mut Session, ours: bool) -> State {
        if let Some(wait) = self
            .config
            .first_caps_delay
            .checked_sub(s.vbus_on_at.elapsed())
        {
            Timer::after(wait).await;
        }
        // The supervisor opened the switch since: no caps without VBUS
        // (tFirstSourceCap counts from vSafe5V). In a contract that is a
        // Hard Reset, as in Ready; before one, overheated it waits to cool,
        // from Off as after a Hard Reset, and any other fault gets VBUS back
        // through a Hard Reset.
        if self.power.telemetry().is_some_and(|t| !t.switch_closed) {
            if s.contract.is_none() && self.overheated() {
                let _ = self.power.set(PowerRequest::Off).await;
                return State::Cooling;
            }
            return hard_reset(self.link, SourceHardResetReason::SupplyFault);
        }
        s.caps_changed = false;
        if ours {
            s.ams_open = true;
        }
        let sent = match self.caps_out(s, ours).await {
            Ok(sent) => sent,
            Err(state) => return state,
        };
        match sent {
            // 9.2.3.3: the GoodCRC stops the NoResponseTimer and resets the
            // counters.
            Ok(()) => {
                s.pd_connected = true;
                s.no_response = None;
                s.hard_reset_count = 0;
                s.caps_count = 0;
                State::WaitRequest
            }
            Err(SendError::HardReset) => State::HardReset { by_sink: true },
            Err(SendError::NotAttached) => State::Detached,
            Err(SendError::Discarded) if ours => {
                s.caps_changed = true;
                self.first_discarded(s).await
            }
            Err(_) if s.contract.is_some() => State::SoftReset,
            Err(_) => match s.no_response {
                // 7.31.5.4: no answer within tNoResponse of a Hard Reset.
                Some(deadline) if Instant::now() >= deadline => {
                    if s.hard_reset_count <= N_HARD_RESET_COUNT {
                        hard_reset(self.link, SourceHardResetReason::NoResponse)
                    } else if s.pd_connected {
                        State::ErrorRecovery
                    } else {
                        State::NoPdSink
                    }
                }
                _ => {
                    // 7.32.6: after nCapsCount the sink does not speak PD.
                    s.caps_count += 1;
                    if s.caps_count >= N_CAPS_COUNT {
                        State::NoPdSink
                    } else {
                        Timer::after(SOURCE_CAP_INTERVAL).await;
                        State::SendCaps { ours: true }
                    }
                }
            },
        }
    }

    /// Sends the caps: Source_Capabilities, in EPR Mode EPR_Source_Capabilities
    /// (9.2.3.3) in chunks. The inner `Result` is the outcome of the send.
    /// Returns `Err` with the state for an EPR send that ended otherwise than
    /// by its GoodCRCs.
    async fn caps_out(
        &mut self,
        s: &mut Session,
        ours: bool,
    ) -> Result<Result<(), SendError>, State> {
        #[cfg(feature = "experimental-epr")]
        if s.epr {
            let block = s.epr_caps_block();
            return match self
                .port
                .send_extended(
                    ExtendedType::EprSourceCapabilities,
                    &block,
                    SENDER,
                    s.revision,
                    if ours {
                        AmsStep::Start
                    } else {
                        AmsStep::Continue
                    },
                )
                .await
            {
                Ok(ExtendedSent::Sent) => Ok(Ok(())),
                // The sink spoke instead of fetching the caps: a Protocol
                // Error in the AMS (9.2.5.1).
                Ok(ExtendedSent::Interrupted(m)) => Err(broken_ams(&m)),
                Err(SendError::NoChunkRequest) => {
                    Err(hard_reset(self.link, SourceHardResetReason::CapsNotFetched))
                }
                Err(e) => Ok(Err(e)),
            };
        }
        let objects: heapless::Vec<u32, MAX_OBJECTS> =
            s.caps.iter().map(|pdo| pdo.bits()).collect();
        let caps =
            Message::data_unchecked(DataType::SourceCapabilities, SENDER, s.revision, &objects);
        Ok(if ours {
            self.port.send_first(caps).await
        } else {
            self.port.send(caps).await
        })
    }

    /// Reads the RDO against the caps; in EPR Mode `pdo` is the PDO copy, which
    /// has to be the advertised one. Returns `Ok(None)` for a Request the caps
    /// cannot give. Returns `Err` with the Hard Reset state for a PDO copy that
    /// is not the advertised one.
    fn requested(
        &self,
        s: &mut Session,
        rdo: u32,
        pdo: Option<u32>,
    ) -> Result<Option<SourceContract>, State> {
        #[cfg(feature = "experimental-epr")]
        {
            s.rdo_epr_capable = rdo & Request::EPR_CAPABLE != 0;
            if let Some(copy) = pdo {
                let advertised = epr::pdo_at(&s.caps, &s.epr_caps, Request::position_of(rdo));
                if advertised.is_some_and(|advertised| advertised.bits() != copy) {
                    return Err(hard_reset(self.link, SourceHardResetReason::EprPdoMismatch));
                }
                return Ok(advertised
                    .and_then(|advertised| Request::parse_for(rdo, advertised))
                    .and_then(|request| {
                        epr::contract(&request, &s.caps, &s.epr_caps, s.revision)
                    }));
            }
        }
        #[cfg(not(feature = "experimental-epr"))]
        let _ = pdo;
        Ok(Request::parse(rdo, &s.caps)
            .and_then(|request| policy::contract(&request, &s.caps, s.revision)))
    }

    /// Checks the Request, or in EPR Mode the EPR_Request with its PDO copy,
    /// which has to be the PDO advertised at its position (7.30.3, 7.30.7.3),
    /// and answers Accept or Reject (PE_SRC_Negotiate_Capability, 9.2.3.4).
    async fn negotiate(&mut self, s: &mut Session, rdo: u32, pdo: Option<u32>) -> State {
        let accepted = match self.requested(s, rdo, pdo) {
            Ok(accepted) => accepted,
            Err(state) => return state,
        };
        match accepted {
            Some(contract) => match self
                .port
                .send(Message::control_unchecked(
                    ControlType::Accept,
                    SENDER,
                    s.revision,
                ))
                .await
            {
                Ok(()) => State::TransitionSupply(contract),
                Err(e) => on_send_error(e),
            },
            None => match self
                .port
                .send(Message::control_unchecked(
                    ControlType::Reject,
                    SENDER,
                    s.revision,
                ))
                .await
            {
                // The old contract stands, unless the caps no longer cover it.
                Ok(()) => match s.contract {
                    Some(contract) if s.still_offered(&contract) => State::Ready,
                    Some(_) => hard_reset(self.link, SourceHardResetReason::ContractNotOffered),
                    None => State::WaitNewCaps,
                },
                Err(e) => on_send_error(e),
            },
        }
    }

    /// Moves the supply to `contract` and sends PS_RDY
    /// (PE_SRC_Transition_Supply, 9.2.3.5), after tSrcTransition unless the
    /// move stays within one PPS or AVS APDO. A power request that is refused
    /// or not answered, or a PS_RDY that fails, is a Hard Reset.
    async fn transition_supply(&mut self, s: &mut Session, contract: SourceContract) -> State {
        // Within the same PPS or AVS APDO the sink expects the new voltage
        // within tPpsSrcTransSmall or Large, without tSrcTransition.
        if !s.contract.is_some_and(|old| old.same_apdo(&contract)) {
            Timer::after(SRC_TRANSITION).await;
        }
        match self
            .power
            .set(contract.power_request(s.contract.as_ref()))
            .await
        {
            Ok(()) => {}
            Err(PowerError::Fault(kind)) => {
                s.health.fault(kind);
                return hard_reset(self.link, SourceHardResetReason::SupplyRefused);
            }
            Err(PowerError::NoAnswer) => {
                return hard_reset(self.link, SourceHardResetReason::SupplyNoAnswer);
            }
        }
        match self
            .port
            .send(Message::control_unchecked(
                ControlType::PsRdy,
                SENDER,
                s.revision,
            ))
            .await
        {
            Ok(()) => {
                if s.contract.is_none() {
                    s.queries.start(s.revision.is_pd3());
                }
                s.contract = Some(contract);
                s.pps_deadline = (contract.kind == SourceContractKind::Pps)
                    .then(|| Instant::now() + PPS_TIMEOUT);
                if contract.kind == SourceContractKind::Pps {
                    // A Current Limit report the power request dropped.
                    let limited = self.power.telemetry().is_some_and(|t| t.current_limited);
                    s.health.current_limit(limited);
                } else {
                    s.health.current_limited = false;
                }
                State::Ready
            }
            Err(SendError::NotAttached) => State::Detached,
            Err(SendError::HardReset) => State::HardReset { by_sink: true },
            // In the transition a Protocol Error is a Hard Reset (9.2.5.1).
            Err(SendError::NoGoodCrc | SendError::Discarded) => {
                hard_reset(self.link, SourceHardResetReason::PsRdyNotAcknowledged)
            }
            Err(
                SendError::Transmit
                | SendError::UnsupportedSop
                | SendError::NoChunkRequest
                | SendError::InvalidMessage,
            ) => hard_reset(self.link, SourceHardResetReason::PsRdyTransmit),
        }
    }

    /// Waits in `WaitNewCaps` (PE_SRC_Wait_New_Capabilities, 9.2.3.13) for new
    /// caps: a change of the derating sends them. The sink's messages are
    /// answered as in Ready.
    async fn wait_new_caps(&mut self, s: &mut Session) -> State {
        if s.ams_open {
            s.ams_open = false;
            return match self.port.ams_done().await {
                Err(SendError::NotAttached) => State::Detached,
                _ => State::WaitNewCaps,
            };
        }
        if self.derated(s) {
            return State::SendCaps { ours: true };
        }
        match select(self.port.receive(IDLE_WAIT), self.power.next_report()).await {
            Either::Second(PowerReport::Fault(kind)) => {
                s.health.fault(kind);
                hard_reset(self.link, SourceHardResetReason::SupplyFault)
            }
            Either::Second(_) => State::WaitNewCaps,
            // Answered as in Ready; without a contract nothing else changes.
            Either::First(Ok(m)) => {
                s.heard(&self.config, &m);
                match self.ready_message(s, m).await {
                    State::Ready => State::WaitNewCaps,
                    next => next,
                }
            }
            Either::First(Err(ReceiveError::Timeout)) => State::WaitNewCaps,
            Either::First(Err(e)) => on_receive_error(e, self.link),
        }
    }

    /// Runs `Ready` (PE_SRC_Ready, 9.2.3.6): the sink's queued message first,
    /// then what is due (the end of an AMS, new caps, an Alert, a query, the
    /// cable poll), then a wait for a message, a supervisor report or the
    /// nearest deadline (PPS timer, held Alert, EPR keep-alive, cable poll).
    async fn ready(&mut self, s: &mut Session) -> State {
        // The sink's message first: a Request taken out of the queue after
        // our own Get_Battery_Status went out would have its Accept collide
        // with the sink's Battery_Status. Also before the end of our AMS:
        // after a discarded first message the AMS end waits for the sink's
        // message (9.2.3.6).
        if self.port.event_waiting() {
            return match self.port.receive(QUEUED).await {
                Ok(m) => {
                    s.heard(&self.config, &m);
                    self.ready_message(s, m).await
                }
                Err(ReceiveError::Timeout) => State::Ready,
                Err(e) => on_receive_error(e, self.link),
            };
        }
        if s.ams_open {
            s.ams_open = false;
            return match self.port.ams_done().await {
                Err(SendError::NotAttached) => State::Detached,
                _ => State::Ready,
            };
        }
        // Entering or leaving the thermal warning: Alert first (4.1.5.3:
        // before reducing power), then the new caps.
        if self.derated(s) {
            s.caps_changed = true;
            if s.revision.is_pd3() {
                s.health.alert |= crate::message::objects::alert::OPERATING_CONDITION_CHANGE;
                return State::Alert;
            }
            return State::Ready;
        }
        if s.caps_changed {
            return State::SendCaps { ours: true };
        }
        // A battery downstream declared changed (`SourceLink::set_battery`).
        let changes = self.link.batteries.take_changes();
        if changes != 0 && s.revision.is_pd3() {
            s.battery_changes |= changes;
            s.health.alert |= alert::BATTERY_STATUS_CHANGE;
        }
        let now = Instant::now();
        let held = s.alert_hold.filter(|&until| until > now);
        if held.is_none() && s.health.alert != 0 && s.revision.is_pd3() {
            s.alert_hold = None;
            return State::Alert;
        }
        if let Some(query) = s.queries.due(now) {
            return State::Query(query);
        }
        if s.contract.is_some() && s.polls_cable(&self.config) {
            match s.cable_status_due {
                Some(due) if due > now => {}
                _ => return State::CableStatus(Sop::SopPrime),
            }
        }
        // The cable poll is due only while the cable can be asked; past and
        // held back it would turn the wait into a spin.
        let cable_poll = s.cable_status_due.filter(|&at| at > now);
        let timeout = [s.pps_deadline, held, s.keep_alive(), cable_poll]
            .into_iter()
            .flatten()
            .map(|deadline| deadline.saturating_duration_since(now))
            .fold(IDLE_WAIT, Duration::min);
        match select3(
            self.port.receive(timeout),
            self.power.next_report(),
            self.link.battery_changed.wait(),
        )
        .await
        {
            // The supervisor opened the switch; the sink is without VBUS, so
            // only a Hard Reset gets it back.
            Either3::Second(PowerReport::Fault(kind)) => {
                s.health.fault(kind);
                hard_reset(self.link, SourceHardResetReason::SupplyFault)
            }
            Either3::Second(PowerReport::CurrentLimit { active }) => {
                s.health.current_limit(active);
                s.alert_hold = Some(Instant::now() + CURRENT_LIMIT_ALERT_HOLD);
                State::Ready
            }
            // The derating itself is read from the telemetry.
            Either3::Second(PowerReport::Ready | PowerReport::CapsChanged { .. }) => State::Ready,
            // Taken at the top of Ready.
            Either3::Third(()) => State::Ready,
            Either3::First(Ok(m)) => {
                s.heard(&self.config, &m);
                self.ready_message(s, m).await
            }
            Either3::First(Err(ReceiveError::Timeout)) => {
                let due =
                    |deadline: Option<Instant>| deadline.is_some_and(|at| Instant::now() >= at);
                if due(s.pps_deadline) {
                    hard_reset(self.link, SourceHardResetReason::PpsTimeout)
                } else if due(s.keep_alive()) {
                    hard_reset(self.link, SourceHardResetReason::EprKeepAlive)
                } else {
                    State::Ready
                }
            }
            Either3::First(Err(e)) => on_receive_error(e, self.link),
        }
    }

    /// Answers a message from the sink while nothing else is going on, and
    /// returns the state that follows.
    async fn ready_message(&mut self, s: &mut Session, m: Message) -> State {
        let revision = s.revision;
        if let Some(state) = self.request_state(s, &m) {
            return state;
        }
        match m.message_type() {
            // In EPR Mode the SPR caps start no negotiation (9.2.3.6).
            #[cfg(feature = "experimental-epr")]
            MessageType::Control(ControlType::GetSourceCap) if s.epr => {
                return State::GiveCaps { epr: false };
            }
            MessageType::Control(ControlType::GetSourceCap) => {
                return State::SendCaps { ours: false };
            }
            #[cfg(feature = "experimental-epr")]
            MessageType::Data(DataType::EprMode) if s.epr_offer.is_some() => {
                return self.epr_mode_message(s, &m);
            }
            MessageType::Control(ControlType::SoftReset) => return State::AcceptSoftReset,
            MessageType::Control(ControlType::VconnSwap) => return State::VconnSwap,
            MessageType::Control(ControlType::Ping) => return State::Ready,
            // Told to downstream, not answered (9.2.7.1.2).
            MessageType::Control(ControlType::NotSupported) => {
                self.link.report(SourceEvent::NotSupportedReceived);
                return State::Ready;
            }
            MessageType::Data(DataType::Bist) => {
                // A UUT only at vSafe5V; anything else is ignored.
                let at_5v = s
                    .contract
                    .is_some_and(|c| c.kind == SourceContractKind::Fixed && c.voltage == SAFE_5V);
                return match BistMode::from_bits(m.object(0).unwrap_or(0)) {
                    BistMode::CarrierMode if at_5v => State::BistCarrier,
                    BistMode::TestData if at_5v => State::BistTestData,
                    _ => State::Ready,
                };
            }
            MessageType::Control(ControlType::GetStatus) => {
                let events = s.health.take_events();
                let status = policy::status(
                    self.power.telemetry(),
                    events,
                    s.cable_limited(&self.config),
                );
                return self
                    .reply(Message::of_block_unchecked(&status, SENDER, revision))
                    .await;
            }
            MessageType::Control(ControlType::GetSourceCapExtended) => {
                let mut block =
                    policy::source_capabilities_extended(&self.config, s.present_pdp(&self.config));
                #[cfg(feature = "experimental-epr")]
                if let Some(offer) = &s.epr_offer {
                    block.epr_pdp = offer.pdp.min(u32::from(spec::EPR_MAX_PDP)) as u8;
                }
                block.batteries = self.link.batteries.get().counts();
                return self
                    .reply(Message::of_block_unchecked(&block, SENDER, revision))
                    .await;
            }
            MessageType::Control(ControlType::GetPpsStatus) => {
                let block = policy::pps_status(self.power.telemetry(), s.health.current_limited);
                return self
                    .reply(Message::of_block_unchecked(&block, SENDER, revision))
                    .await;
            }
            MessageType::Control(ControlType::GetRevision) => {
                return self
                    .reply(Revision::IMPLEMENTED.message_unchecked(SENDER, revision))
                    .await;
            }
            MessageType::Control(ControlType::GetSourceInfo) => {
                #[cfg_attr(not(feature = "experimental-epr"), allow(unused_mut))]
                let mut info = policy::source_info(&self.config, s.present_pdp(&self.config));
                #[cfg(feature = "experimental-epr")]
                if let Some(offer) = &s.epr_offer {
                    info.maximum_pdp = crate::units::Milliwatts(offer.pdp * 1000);
                    info.guaranteed_pdp = info.maximum_pdp;
                }
                return self.reply(info.message_unchecked(SENDER, revision)).await;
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
                ExtendedControlType::EprKeepAlive if s.epr => {
                    let ack = ExtendedControl::new(ExtendedControlType::EprKeepAliveAck);
                    return self.reply(ack.message_unchecked(SENDER, revision)).await;
                }
                ExtendedControlType::EprGetSourceCap if s.epr_offer.is_some() => {
                    return if s.epr {
                        State::SendCaps { ours: false }
                    } else {
                        State::GiveCaps { epr: true }
                    };
                }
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
        // From the batteries downstream declared (`SourceLink::set_battery`),
        // else Not_Supported.
        if let Some(answer) = self.link.batteries.get().answer(&m, SENDER, revision) {
            return self.reply(answer).await;
        }
        if m.is(ExtendedType::GetBatteryCap) || m.is(ExtendedType::GetBatteryStatus) {
            return self
                .reply(Message::not_supported_unchecked(SENDER, revision))
                .await;
        }
        // The sink reports a change: ask what happened.
        if m.is(DataType::Alert) && revision.is_pd3() {
            let alerts = Alert::from_bits(m.object(0).unwrap_or(0)).type_of_alert;
            let battery = alerts & alert::BATTERY_STATUS_CHANGE != 0;
            s.queries.pending = Some(if battery {
                Query::BatteryStatus
            } else {
                Query::Status
            });
            return State::Ready;
        }
        if m.is(DataType::SinkCapabilities) {
            let reply = Reply {
                message: m,
                chunks: None,
            };
            apply_reply(Query::SinkCap, &reply, &mut s.device, &mut s.queries);
            return State::Ready;
        }
        // A late answer to one of the queries.
        let late_answer = m.is(DataType::BatteryStatus)
            || m.is(ExtendedType::Status)
            || m.is(ExtendedType::BatteryCapabilities)
            || m.is(ExtendedType::ManufacturerInfo)
            || m.is(ExtendedType::SinkCapabilitiesExtended);
        if late_answer {
            return State::Ready;
        }
        if answer::out_of_place(&m) {
            return State::SoftReset;
        }
        self.reply(Message::not_supported_unchecked(SENDER, revision))
            .await
    }

    /// Sends `message` as an answer inside the sink's AMS: Rp stays as it is.
    async fn reply(&mut self, message: Message) -> State {
        match self.port.send(message).await {
            Ok(()) => State::Ready,
            Err(e) => on_send_error(e),
        }
    }

    #[cfg(feature = "experimental-epr")]
    /// Sends caps that start no negotiation (PE_SRC_Give_Source_Cap, 9.2.3.15):
    /// the SPR ones in EPR Mode, the EPR ones in SPR Mode, which an SPR sink
    /// takes as information only (7.30.8).
    async fn give_caps(&mut self, s: &mut Session, epr: bool) -> State {
        if !epr {
            let objects: heapless::Vec<u32, MAX_OBJECTS> =
                s.caps.iter().map(|pdo| pdo.bits()).collect();
            let caps =
                Message::data_unchecked(DataType::SourceCapabilities, SENDER, s.revision, &objects);
            return self.reply(caps).await;
        }
        let block = s.epr_caps_block();
        match self
            .port
            .send_extended(
                ExtendedType::EprSourceCapabilities,
                &block,
                SENDER,
                s.revision,
                AmsStep::Continue,
            )
            .await
        {
            Ok(ExtendedSent::Sent) => State::Ready,
            // The sink broke the AMS after chunk 0 went through: a Protocol
            // Error (9.2.5.1), as in the sink's answer to EPR_Get_Sink_Cap.
            Ok(ExtendedSent::Interrupted(m)) => {
                s.heard(&self.config, &m);
                broken_ams(&m)
            }
            Err(e) => on_send_error(e),
        }
    }

    #[cfg(feature = "experimental-epr")]
    /// Handles the sink's EPR_Mode message in Ready: Enter in SPR Mode starts
    /// the entry, Exit in EPR Mode ends it in an SPR contract and is a Hard
    /// Reset in an EPR one (7.30.7). Any other action is a Soft Reset (7.30.1
    /// step 1).
    fn epr_mode_message(&self, s: &mut Session, m: &Message) -> State {
        let Some(mode) = m.epr_mode() else {
            return State::SoftReset;
        };
        match mode.action {
            EprModeAction::Enter if !s.epr => State::EprEntry,
            EprModeAction::Exit if s.epr => {
                if !s.contract.is_some_and(|contract| contract.is_spr()) {
                    return hard_reset(self.link, SourceHardResetReason::EprExitInEprContract);
                }
                // PE_SRC_EPR_Mode_Exit_Received: Source_Capabilities within
                // tFirstSourceCap (7.30.7.1 step 3).
                s.epr = false;
                self.link.report(SourceEvent::EprExited);
                State::SendCaps { ours: true }
            }
            _ => State::SoftReset,
        }
    }

    #[cfg(feature = "experimental-epr")]
    /// Runs the Source EPR Mode Entry (7.30.1, 9.2.26.3.1): the RDO and the
    /// source's state checked (the 5 V
    /// PDO carries EPR Capable for an EPR source), Enter Acknowledged, the
    /// cable checked (discovered again if VCONN is on and it gave no answer
    /// yet), then Enter Succeeded and the EPR caps, or Enter Failed and back to
    /// Ready in the SPR contract.
    async fn epr_entry(&mut self, s: &mut Session) -> State {
        if !s.rdo_epr_capable {
            return self
                .epr_enter_failed(s, EprEnterFailure::RdoNotEprCapable)
                .await;
        }
        if s.contract.is_none() || self.overheated() {
            return self
                .epr_enter_failed(s, EprEnterFailure::SourceUnable)
                .await;
        }
        let ack =
            EprMode::action(EprModeAction::EnterAcknowledged).message_unchecked(SENDER, s.revision);
        if let Err(e) = self.port.send(ack).await {
            return on_send_error(e);
        }
        // 7.30.1 step 4: a cable known from Discover Identity is not asked
        // again. Step 5: to ask an unknown one the source has to be the VCONN
        // source; failing that, the entry fails (0x02). Without Ra there is
        // no e-marker, nobody supplies VCONN and there is nothing to swap.
        if s.cable_plug.is_none() && !s.vconn_source && s.ra {
            match self.take_vconn(s).await {
                Ok(true) => Timer::after(VCONN_STABLE).await,
                Ok(false) => {
                    return self
                        .epr_enter_failed(s, EprEnterFailure::NotVconnSource)
                        .await;
                }
                Err(state) => return state,
            }
        }
        if s.cable_plug.is_none() && s.vconn_source {
            if s.cable_needs_soft_reset {
                match self.cable_soft_reset(Sop::SopPrime).await {
                    Ok(None) => s.cable_needs_soft_reset = false,
                    // The sink broke its own AMS: Protocol Error.
                    Ok(Some(m)) => return broken_ams(&m),
                    Err(e) => return on_send_error(e),
                }
            }
            let request =
                Message::discover_identity_unchecked(Sender::PortToCable, SpecRevision::V3);
            // Inside the sink's AMS. Hard Reset Signaling instead of the
            // plug's GoodCRC comes as `SendError::HardReset`: the port took
            // it and queues no event.
            match cable::ask(&mut self.port, Sop::SopPrime, request, AmsStep::Continue).await {
                Ok(PlugAnswer::Answer(m)) => {
                    self.cable_identified(s, &m);
                    s.cable = m.cable_max_current().or(s.cable);
                }
                // A silent plug: the cable stays unknown.
                Ok(PlugAnswer::Silent | PlugAnswer::NoAnswer) => {}
                // The sink broke its own AMS: a Protocol Error. Its message
                // that dropped ours waits in the events.
                Ok(PlugAnswer::Partner(Some(m))) => return broken_ams(&m),
                Ok(PlugAnswer::Partner(None)) => {
                    return match self.port.receive(QUEUED).await {
                        Ok(m) => broken_ams(&m),
                        Err(ReceiveError::Timeout) => State::SoftReset,
                        Err(e) => on_receive_error(e, self.link),
                    };
                }
                Err(e) => return on_send_error(e),
            }
        }
        // 7.30.1 step 6: 50 V, 5 A, EPR Capable. Without Ra there is no
        // e-marker to ask.
        if !s.cable_plug.is_some_and(|cable| cable.epr()) {
            return self
                .epr_enter_failed(s, EprEnterFailure::CableNotEprCapable)
                .await;
        }
        let succeeded =
            EprMode::action(EprModeAction::EnterSucceeded).message_unchecked(SENDER, s.revision);
        match self.port.send(succeeded).await {
            Ok(()) => {
                s.epr = true;
                s.offer(&self.config);
                self.link.report(SourceEvent::EprEntered);
                State::SendCaps { ours: true }
            }
            Err(e) => on_send_error(e),
        }
    }

    #[cfg(feature = "experimental-epr")]
    /// Takes VCONN from the sink inside its EPR entry: PE_VCS_Send_Swap
    /// (9.2.21.1), VCONN_Swap to become the VCONN source, tVconnSwapDelayDFP
    /// after handing it away. On Accept: VCONN on and PS_RDY (9.2.21.7,
    /// 9.2.21.8), and the plugs get a Soft Reset before we talk to them.
    /// PE_VCS_Force_VCONN (a "May" after Not_Supported, 9.2.21.9) is not taken:
    /// the sink took VCONN in a swap before and supplies it, two sources on the
    /// line would be worse than no EPR. Returns `Ok(false)` for Reject, Wait,
    /// Not_Supported, no answer or a board without VCONN. Returns `Err` with
    /// the state for a Protocol Error, a Hard Reset or a detach.
    async fn take_vconn(&mut self, s: &mut Session) -> Result<bool, State> {
        if !self.port.can_supply_vconn() {
            return Ok(false);
        }
        if let Some(released) = s.vconn_released_at {
            Timer::at(released + VCONN_SWAP_DELAY_DFP).await;
        }
        let swap = Message::control_unchecked(ControlType::VconnSwap, SENDER, s.revision);
        if let Err(e) = self.port.send(swap).await {
            return Err(on_send_error(e));
        }
        match self.port.receive(SENDER_RESPONSE).await {
            Ok(m) if m.is(ControlType::Accept) => {}
            Ok(m)
                if m.is(ControlType::Reject)
                    || m.is(ControlType::Wait)
                    || m.is(ControlType::NotSupported) =>
            {
                return Ok(false);
            }
            Ok(m) => return Err(broken_ams(&m)),
            Err(ReceiveError::Timeout) => return Ok(false),
            Err(e) => return Err(on_receive_error(e, self.link)),
        }
        self.vconn_taken(s).await.map_err(on_send_error)?;
        Ok(true)
    }

    #[cfg(feature = "experimental-epr")]
    /// Fails the entry (PE_SRC_EPR_Mode_Entry_Failed): reports `failure`, sends
    /// Enter Failed, then Ready in the SPR contract.
    async fn epr_enter_failed(&mut self, s: &mut Session, failure: EprEnterFailure) -> State {
        self.link.report(SourceEvent::EprEntryFailed(failure));
        let failed = EprMode::enter_failed(failure).message_unchecked(SENDER, s.revision);
        self.reply(failed).await
    }

    /// Sends Get_Status to a plug of an active cable (6.5.3, Table 6.52). The
    /// partner's message comes first and is handled as in Ready. A plug in
    /// Thermal Shutdown, or at its Maximum Operating Temperature (Table 6.44),
    /// cuts the caps to 3 A until both plugs are below it again; a plug that
    /// does not acknowledge is Soft Reset (9.2.26.2.3).
    async fn cable_status(&mut self, s: &mut Session, sop: Sop) -> State {
        let index = usize::from(sop == Sop::SopDoublePrime);
        let far = s.cable_plug.is_some_and(|cable| cable.sop_double_prime);
        let next = |s: &mut Session| {
            if sop == Sop::SopPrime && far {
                State::CableStatus(Sop::SopDoublePrime)
            } else {
                s.cable_status_due = Some(Instant::now() + CABLE_STATUS_POLL);
                State::Ready
            }
        };
        // After a VCONN Swap the plugs' protocol layers start over first
        // (8.6.1.2.1): SOP', and SOP'' for a far plug.
        if s.cable_needs_soft_reset && sop == Sop::SopPrime {
            s.ams_open = true;
            for &plug in cable::plugs(far) {
                match self.cable_soft_reset(plug).await {
                    Ok(None) => {}
                    Ok(Some(m)) => {
                        s.heard(&self.config, &m);
                        return self.ready_message(s, m).await;
                    }
                    Err(e) => return on_send_error(e),
                }
            }
            s.cable_needs_soft_reset = false;
        }
        let request = Message::control_unchecked(
            ControlType::GetStatus,
            Sender::PortToCable,
            SpecRevision::V3,
        );
        // An AMS of ours (7.2): Rp to SinkTxNG first, back in Ready.
        s.ams_open = true;
        match cable::ask(&mut self.port, sop, request, AmsStep::Start).await {
            // The sink's message came first (Table 7.3): Ready handles it,
            // then the plug is asked again.
            Ok(PlugAnswer::Partner(None)) => State::Ready,
            Ok(PlugAnswer::Silent) => match self.cable_soft_reset(sop).await {
                Ok(Some(m)) => {
                    s.cable_status_due = Some(Instant::now() + CABLE_STATUS_POLL);
                    s.heard(&self.config, &m);
                    self.ready_message(s, m).await
                }
                Ok(None) => next(s),
                Err(e) => on_send_error(e),
            },
            Ok(PlugAnswer::Answer(m)) => {
                if m.is(ExtendedType::Status) {
                    let status = CableStatus::parse(m.extended_data().unwrap_or(&[]));
                    s.cable_status[index] = Some(status);
                    self.link.report(SourceEvent::CableStatus {
                        sop,
                        temperature: status.temperature(),
                        thermal_shutdown: status.thermal_shutdown,
                    });
                    self.cable_heat(s);
                }
                next(s)
            }
            Ok(PlugAnswer::Partner(Some(m))) => {
                s.cable_status_due = Some(Instant::now() + CABLE_STATUS_POLL);
                s.heard(&self.config, &m);
                self.ready_message(s, m).await
            }
            Ok(PlugAnswer::NoAnswer) => next(s),
            Err(e) => on_send_error(e),
        }
    }

    /// Answers the sink's VCONN_Swap (7.13, 9.2.21): a board without VCONN
    /// rejects it (9.2.21.4), and so does a source without Ra that is not the
    /// VCONN source; the VCONN source never does. As the VCONN source: Accept,
    /// the sink's PS_RDY within tVconnSourceTimeout (else Hard Reset,
    /// 9.2.21.5), then VCONN off within tVconnSourceOff. Else: Accept, VCONN
    /// on, PS_RDY within tVconnSourceOn; the cable plugs get a Soft Reset
    /// before we talk to them.
    async fn vconn_swap(&mut self, s: &mut Session) -> State {
        // Without Ra there is no e-marker and nobody supplies VCONN: an
        // Accept would have both ends turn it on (9.2.21.3). Reject is the
        // answer of the port that is not the VCONN source (7.13).
        if !self.port.can_supply_vconn() || !s.vconn_source && !s.ra {
            return self
                .reply(Message::control_unchecked(
                    ControlType::Reject,
                    SENDER,
                    s.revision,
                ))
                .await;
        }
        let accept = Message::control_unchecked(ControlType::Accept, SENDER, s.revision);
        if let Err(e) = self.port.send(accept).await {
            return on_send_error(e);
        }
        if s.vconn_source {
            return match self.port.receive(VCONN_SOURCE_TIMEOUT).await {
                Ok(m) if m.is(ControlType::PsRdy) => {
                    s.heard(&self.config, &m);
                    match self.port.set_vconn(false).await {
                        Ok(()) => {
                            s.vconn_source = false;
                            #[cfg(feature = "experimental-epr")]
                            {
                                s.vconn_released_at = Some(Instant::now());
                            }
                            self.link.report(SourceEvent::VconnSwapped {
                                vconn_source: false,
                            });
                            State::Ready
                        }
                        Err(e) => on_send_error(e),
                    }
                }
                Ok(m) => broken_ams(&m),
                Err(ReceiveError::Timeout) => {
                    hard_reset(self.link, SourceHardResetReason::VconnSwapNoPsRdy)
                }
                Err(e) => on_receive_error(e, self.link),
            };
        }
        match self.vconn_taken(s).await {
            Ok(()) => State::Ready,
            Err(e) => on_send_error(e),
        }
    }

    /// The new VCONN source's side of a VCONN Swap after the Accept (9.2.21.7,
    /// 9.2.21.8): VCONN on, PS_RDY. The plugs were powered by the sink until
    /// now, so they get a Soft Reset before the source talks to them.
    async fn vconn_taken(&mut self, s: &mut Session) -> Result<(), SendError> {
        self.port.set_vconn(true).await?;
        s.vconn_source = true;
        s.cable_needs_soft_reset = true;
        let ps_rdy = Message::control_unchecked(ControlType::PsRdy, SENDER, s.revision);
        self.port.send(ps_rdy).await?;
        self.link
            .report(SourceEvent::VconnSwapped { vconn_source: true });
        Ok(())
    }

    /// Sets `cable_hot` from the plugs' last status: a plug in Thermal
    /// Shutdown, or at or above its Maximum Operating Temperature, makes the
    /// cable hot. A change offers new caps.
    fn cable_heat(&self, s: &mut Session) {
        let limit = s
            .cable_plug
            .and_then(|cable| cable.max_operating_temperature)
            .filter(|&limit| limit > 0);
        let hot = s.cable_status.iter().flatten().any(|status| {
            status.thermal_shutdown
                || limit.is_some_and(|limit| status.temperature().is_some_and(|t| t >= limit))
        });
        if hot != s.cable_hot {
            s.cable_hot = hot;
            s.offer(&self.config);
            s.caps_changed = true;
            self.link.report(SourceEvent::CableHot(hot));
        }
    }

    /// Sends Soft_Reset to the plug on `sop` (PE_DFP_VCS_CBL_Send_Soft_Reset,
    /// 9.2.26.2.3): the plug's protocol layer and ours on that SOP* start
    /// over; without its Accept, Cable Reset. A message of the sink meanwhile
    /// ends it: it came while we waited for the Accept, or it discarded our
    /// Soft_Reset before that went out (7.3, Table 7.3), and then it is taken
    /// from the queue. Either way it comes back, to be handled as in Ready, and
    /// the plug is not reset: it is asked again later. Returns
    /// `Ok(Some(message))` for that message and `Ok(None)` once the plug is
    /// reset, by Soft_Reset or by Cable Reset. Returns `Err` for a detach or
    /// Hard Reset on the way.
    async fn cable_soft_reset(&mut self, sop: Sop) -> Result<Option<Message>, SendError> {
        match cable::soft_reset(&mut self.port, sop).await? {
            PlugReset::Accepted => Ok(None),
            PlugReset::Partner(Some(m)) => Ok(Some(m)),
            PlugReset::Partner(None) => match self.port.receive(QUEUED).await {
                Ok(m) => Ok(Some(m)),
                // Discarded with nothing queued: taken as the transmission
                // error of 9.2.26.2.3.1, Cable Reset.
                Err(ReceiveError::Timeout) => {
                    self.port.cable_reset().await?;
                    Ok(None)
                }
                Err(ReceiveError::HardReset) => Err(SendError::HardReset),
                Err(ReceiveError::Detached) => Err(SendError::NotAttached),
            },
            PlugReset::Silent | PlugReset::NotAccepted => {
                self.port.cable_reset().await?;
                Ok(None)
            }
        }
    }

    /// Sends `query` to the sink and applies its answer (`apply_reply`), then
    /// goes on to the next question or to Ready. A Request or a Soft_Reset
    /// instead of the answer is handled first, and the question is asked again
    /// once that is over.
    async fn query(&mut self, s: &mut Session, query: Query) -> State {
        s.queries.pending = None;
        s.queries.asked_at = Some(Instant::now());
        let revision = s.revision;
        let message = match query {
            Query::Identity => Message::discover_identity_unchecked(SENDER, revision),
            // Target 0: the port (Table 6.56).
            Query::Manufacturer => Message::of_block_unchecked(
                &ManufacturerInfoTarget {
                    target: 0,
                    battery: 0,
                },
                SENDER,
                revision,
            ),
            Query::SinkCap => Message::control_unchecked(ControlType::GetSinkCap, SENDER, revision),
            Query::SinkCapExt => {
                Message::control_unchecked(ControlType::GetSinkCapExtended, SENDER, revision)
            }
            Query::BatteryCap => {
                Message::extended_unchecked(ExtendedType::GetBatteryCap, SENDER, revision, &[0])
            }
            Query::BatteryStatus => {
                Message::extended_unchecked(ExtendedType::GetBatteryStatus, SENDER, revision, &[0])
            }
            Query::Status => Message::control_unchecked(ControlType::GetStatus, SENDER, revision),
        };
        s.ams_open = true;
        match self.port.send_first(message).await {
            Ok(()) => {}
            // Asked again once the sink's message is handled.
            Err(SendError::Discarded) => {
                s.queries.pending = Some(query);
                return self.first_discarded(s).await;
            }
            Err(e) => return on_send_error(e),
        }
        let next = |s: &mut Session| match s.queries.after(query) {
            Some(following) => State::Query(following),
            None => {
                s.device.queried = true;
                State::Ready
            }
        };
        // A Request or a Soft_Reset instead of the answer: the query is
        // asked again once that is over.
        match self.receive_reply(revision).await {
            Ok(reply) if let Some(state) = self.request_state(s, &reply.message) => {
                s.heard(&self.config, &reply.message);
                s.queries.pending = Some(query);
                state
            }
            Ok(reply) if reply.message.is(ControlType::SoftReset) => {
                s.queries.pending = Some(query);
                State::AcceptSoftReset
            }
            Ok(reply) => {
                s.heard(&self.config, &reply.message);
                apply_reply(query, &reply, &mut s.device, &mut s.queries);
                next(s)
            }
            Err(ReceiveError::Timeout) => next(s),
            Err(e) => on_receive_error(e, self.link),
        }
    }

    /// Receives the reply to a query, with the rest of a chunked answer fetched
    /// chunk by chunk. A message that is not the next chunk ends the fetch and
    /// is the reply, so a Request or Soft_Reset in between is not lost.
    async fn receive_reply(&mut self, revision: SpecRevision) -> Result<Reply, ReceiveError> {
        let first = self.port.receive(SENDER_RESPONSE).await?;
        let (message, chunks) = self.port.fetch_chunks(first, SENDER, revision).await?;
        Ok(Reply { message, chunks })
    }

    /// Sends Soft_Reset (PE_SRC_Send_Soft_Reset, 9.2.5.1.1) and waits
    /// SenderResponseTimer for Accept, then the Source_Capabilities go out. Any
    /// other answer is a Hard Reset.
    async fn soft_reset(&mut self, s: &mut Session) -> State {
        s.ams_open = true;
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
                Ok(m) if m.is(ControlType::Accept) => State::SendCaps { ours: true },
                Ok(_) | Err(ReceiveError::Timeout) => {
                    hard_reset(self.link, SourceHardResetReason::SoftResetNotAccepted)
                }
                Err(e) => on_receive_error(e, self.link),
            },
            Err(SendError::NotAttached) => State::Detached,
            Err(SendError::HardReset) => State::HardReset { by_sink: true },
            // The sink's own Soft_Reset crossed ours: answer it.
            Err(SendError::Discarded) => match self.port.receive(QUEUED).await {
                Ok(m) if m.is(ControlType::SoftReset) => State::AcceptSoftReset,
                Ok(_) | Err(ReceiveError::Timeout) => {
                    hard_reset(self.link, SourceHardResetReason::SoftResetNotAcknowledged)
                }
                Err(e) => on_receive_error(e, self.link),
            },
            Err(_) => hard_reset(self.link, SourceHardResetReason::SoftResetNotAcknowledged),
        }
    }

    /// Handles the discard of the first message of an AMS of ours: the sink's
    /// message came first (7.3). In an Explicit Contract that is no Soft Reset,
    /// the message is handled as in Ready; before one it is a Protocol Error,
    /// unless it is the sink's own Soft_Reset (9.2.5.1).
    async fn first_discarded(&mut self, s: &mut Session) -> State {
        if s.contract.is_some() {
            return State::Ready;
        }
        match self.port.receive(QUEUED).await {
            Ok(m) => broken_ams(&m),
            Err(ReceiveError::Timeout) => State::SoftReset,
            Err(e) => on_receive_error(e, self.link),
        }
    }

    /// Runs a Hard Reset (PE_SRC_Hard_Reset, 9.2.3.9, or
    /// PE_SRC_Hard_Reset_Received, 9.2.3.10, then PE_SRC_Transition_to_default,
    /// 9.2.3.11): the engine sends the Hard Reset signaling unless the sink
    /// did, waits tPSHardReset, switches VBUS and VCONN off, waits tSrcRecover,
    /// then brings VCONN and vSafe5V back and starts the NoResponseTimer.
    /// Returns the state that follows: `SendCaps`, or the state for a supply
    /// that stays off.
    async fn run_hard_reset(&mut self, s: &mut Session, by_sink: bool) -> State {
        let no_response = Instant::now() + NO_RESPONSE;
        if !by_sink {
            s.hard_reset_count += 1;
            if let Err(SendError::NotAttached) = self.port.hard_reset().await {
                return State::Detached;
            }
        }
        Timer::after(PS_HARD_RESET).await;
        let _ = self.power.set(PowerRequest::Off).await;
        let _ = self.port.set_vconn(false).await;
        // tSrcRecover, watching for the sink leaving meanwhile: VBUS must
        // not come back on a bare connector. Longer after EPR Mode.
        let recover = if s.in_epr() {
            SRC_RECOVER_EPR
        } else {
            SRC_RECOVER
        };
        let recover_until = Instant::now() + recover;
        while Instant::now() < recover_until && self.port.is_attached() {
            self.link.beat();
            Timer::after(RECOVER_POLL).await;
        }
        // Whatever the sink sent during the reset (its own Hard Reset, a
        // Request for the old contract) is history.
        if !self.port.drain_messages() {
            return State::Detached;
        }
        if s.ra {
            let _ = self.port.set_vconn(true).await;
        }
        s.after_hard_reset(&self.config, self.allowed_current());
        if s.ra {
            Timer::after(VCONN_STABLE).await;
        }
        s.no_response = Some(no_response);
        match self.vsafe5v_on(s).await {
            Ok(()) => State::SendCaps { ours: true },
            Err(state) => state,
        }
    }

    /// Switches the supply to vSafe5V at an attach, after a Hard Reset or after
    /// cooling down. A fault left from before (VBUS seen with the switch open,
    /// an overheat under a non-PD sink) waits for an Off, without which the
    /// supervisor refuses. The first caps count from here (tFirstSourceCap).
    /// Returns `Err` with the state for a supply that stays off.
    async fn vsafe5v_on(&mut self, s: &mut Session) -> Result<(), State> {
        if self
            .power
            .telemetry()
            .is_some_and(|t| t.state == PowerState::Fault)
        {
            let _ = self.power.set(PowerRequest::Off).await;
        }
        match self.power.set(self.safe_5v()).await {
            Ok(()) => {
                s.vbus_on_at = Instant::now();
                Ok(())
            }
            Err(PowerError::Fault(FaultKind::Overtemperature)) => Err(State::Cooling),
            Err(_) => Err(State::NoPdSink),
        }
    }
}

/// The engine's states. `State::public` maps them to `SourceState`, whose
/// docs say what each one is.
#[derive(Clone, Copy, PartialEq, Debug)]
enum State {
    VconnOn,
    DiscoverCable {
        /// The number of the try: 0 is the first, in PD 3.x; the next one asks
        /// with the PD 2.0 VDM version.
        attempt: u32,
    },
    /// The caps go out.
    SendCaps {
        /// An AMS the engine starts (Rp to SinkTxNG); `false` for the answer
        /// to Get_Source_Cap.
        ours: bool,
    },
    WaitRequest,
    /// The Request is checked.
    Negotiate {
        /// The RDO.
        rdo: u32,
        /// The PDO copy of an EPR_Request in EPR Mode. It is `None` for a
        /// Request.
        pdo: Option<u32>,
    },
    /// The contract the supply moves to.
    TransitionSupply(SourceContract),
    /// Caps that start no negotiation (PE_SRC_Give_Source_Cap): the SPR ones
    /// for Get_Source_Cap in EPR Mode, the EPR ones for EPR_Get_Source_Cap in
    /// SPR Mode.
    #[cfg(feature = "experimental-epr")]
    GiveCaps {
        /// The EPR caps, for EPR_Get_Source_Cap; else the SPR ones.
        epr: bool,
    },
    /// The sink's EPR_Mode (Enter). Its Data, the EPR Sink Operational PDP
    /// (Table 6.28), is not used: the source offers what it has.
    #[cfg(feature = "experimental-epr")]
    EprEntry,
    /// Get_Status to the plug on this SOP*.
    CableStatus(Sop),
    /// The sink's VCONN_Swap (9.2.21.2 to 9.2.21.8).
    VconnSwap,
    /// A Request was rejected without a contract: the caps go out again only
    /// when they change (9.2.3.13).
    WaitNewCaps,
    Ready,
    /// The question that is out.
    Query(Query),
    Alert,
    BistCarrier,
    BistTestData,
    SoftReset,
    AcceptSoftReset,
    HardReset {
        /// `true` when the sink sent the Hard Reset.
        by_sink: bool,
    },
    ErrorRecovery,
    Detached,
    NoPdSink,
    Cooling,
}

impl State {
    /// The state as downstream sees it; `GiveCaps` shows as `SendCaps`.
    const fn public(self) -> SourceState {
        match self {
            State::VconnOn => SourceState::VconnOn,
            State::DiscoverCable { .. } => SourceState::DiscoverCable,
            State::SendCaps { .. } => SourceState::SendCaps,
            State::WaitRequest => SourceState::WaitRequest,
            State::Negotiate { .. } => SourceState::Negotiate,
            State::TransitionSupply(_) => SourceState::TransitionSupply,
            #[cfg(feature = "experimental-epr")]
            State::GiveCaps { .. } => SourceState::SendCaps,
            #[cfg(feature = "experimental-epr")]
            State::EprEntry => SourceState::EprEntry,
            State::CableStatus(_) => SourceState::CableStatus,
            State::VconnSwap => SourceState::VconnSwap,
            State::WaitNewCaps => SourceState::WaitNewCaps,
            State::Ready => SourceState::Ready,
            State::Query(_) => SourceState::Query,
            State::Alert => SourceState::Alert,
            State::BistCarrier => SourceState::BistCarrier,
            State::BistTestData => SourceState::BistTestData,
            State::SoftReset => SourceState::SoftReset,
            State::AcceptSoftReset => SourceState::AcceptSoftReset,
            State::HardReset { by_sink } => SourceState::HardReset { by_sink },
            State::ErrorRecovery => SourceState::ErrorRecovery,
            State::Detached => SourceState::Detached,
            State::NoPdSink => SourceState::NoPdSink,
            State::Cooling => SourceState::Cooling,
        }
    }
}

/// Everything the engine knows between the states of one attach session.
struct Session {
    /// The CC line PD runs on.
    line: CcLine,
    /// The other CC line shows Ra: a cable with an e-marker, so the engine
    /// starts in `VconnOn`.
    ra: bool,
    /// When VBUS last reached vSafe5V: tFirstSourceCap counts from here.
    vbus_on_at: Instant,
    /// The SPR caps on offer, as `Session::offer` builds them.
    caps: Caps,
    /// CapsCounter (7.32.6): Source_Capabilities sent without a GoodCRC.
    caps_count: u32,
    /// The Explicit Contract. It is `None` before the first PS_RDY and after a
    /// Hard Reset.
    contract: Option<SourceContract>,
    /// The cable's VBUS current rating from Discover Identity on SOP'. It is
    /// `None` until the cable was asked, and if it gave no usable answer.
    cable: Option<Milliamps>,
    /// The current the supervisor allows, which cuts the caps.
    derate: Milliamps,
    /// The lowest Specification Revision the sink has spoken, V3 before it
    /// spoke (`Session::heard`).
    revision: SpecRevision,
    /// HardResetCounter (7.32.5): Hard Resets sent since the sink last
    /// acknowledged the caps.
    hard_reset_count: u32,
    /// The deadline of NoResponseTimer (7.31.5.4), which runs from a Hard Reset
    /// until the sink acknowledges the caps. It is `None` while it does not
    /// run.
    no_response: Option<Instant>,
    /// The sink acknowledged a message at some point in this attachment: it
    /// speaks PD.
    pd_connected: bool,
    /// What the queries learned about the sink.
    device: DeviceInfo,
    /// The queries of the first round, and the Battery_Status poll.
    queries: DeviceQueries,
    /// The event flags and Alert bits of the supply's faults and Current
    /// Limit mode.
    health: Health,
    /// The deadline of SourcePPSCommTimer. It is `None` unless the contract is
    /// a PPS APDO.
    pps_deadline: Option<Instant>,
    /// Rp sits at SinkTxNG because the engine started an AMS; Ready puts it
    /// back (7.2).
    ams_open: bool,
    /// The supervisor's current limit changed under a contract: the caps go
    /// out again.
    caps_changed: bool,
    /// The time until which Alerts wait (`CURRENT_LIMIT_ALERT_HOLD`). It is
    /// `None` while none is held.
    alert_hold: Option<Instant>,
    /// The batteries of the next Alert's Battery Status Change, as
    /// `Batteries::take_changes` gives them.
    battery_changes: u8,
    /// In EPR Mode: from Enter Succeeded to a Hard Reset, an EPR Mode Exit
    /// or the detach; a Soft Reset keeps it.
    #[cfg(feature = "experimental-epr")]
    epr: bool,
    /// What the source offers in EPR. It is `None` for an SPR source.
    #[cfg(feature = "experimental-epr")]
    epr_offer: Option<SourceEpr>,
    /// The EPR PDOs of the caps, from position 8; offered in EPR Mode.
    #[cfg(feature = "experimental-epr")]
    epr_caps: EprCaps,
    /// EPR Capable was set in the last RDO (7.30.1 step 2a).
    #[cfg(feature = "experimental-epr")]
    rdo_epr_capable: bool,
    /// The deadline of SourceEPRKeepAliveTimer, which runs in EPR Mode and
    /// Ready. It is `None` otherwise.
    #[cfg(feature = "experimental-epr")]
    epr_keep_alive: Option<Instant>,
    /// The port supplies VCONN: from VconnOn, and after a VCONN Swap that
    /// gave it to us. Only the VCONN source talks to the cable plugs (7.13).
    vconn_source: bool,
    /// We became the VCONN source in a VCONN Swap: SOP' and SOP'' get a
    /// Soft Reset before anything else (8.6.1.2.1).
    cable_needs_soft_reset: bool,
    /// When we last handed VCONN to the sink (tVconnSwapDelayDFP). It is `None`
    /// until we did in this session.
    #[cfg(feature = "experimental-epr")]
    vconn_released_at: Option<Instant>,
    /// The cable plug's Discover Identity answer on SOP'. It is `None` until
    /// the cable answered.
    cable_plug: Option<CableCapabilities>,
    /// The revision the cable plug answered in.
    cable_revision: SpecRevision,
    /// The last Get_Status of each plug, SOP' and SOP''. An entry is `None`
    /// until that plug answered.
    cable_status: [Option<CableStatus>; 2],
    /// The caps are cut to 3 A for a hot active cable.
    cable_hot: bool,
    /// The time of the next Get_Status to an active cable. It is `None` before
    /// the first one, which is then due at once.
    cable_status_due: Option<Instant>,
}

impl Session {
    /// Starts the session of an attachment on `line`, with the caps for a
    /// cable of unknown rating and PD 3.x.
    fn new(config: &SourceConfig, line: CcLine, ra: bool, derate: Milliamps) -> Self {
        let mut session = Session {
            line,
            ra,
            vbus_on_at: Instant::now(),
            caps: policy::offered_caps(config, DEFAULT_CURRENT, derate, SpecRevision::V3),
            caps_count: 0,
            contract: None,
            cable: None,
            derate,
            revision: SpecRevision::V3,
            hard_reset_count: 0,
            no_response: None,
            pd_connected: false,
            device: DeviceInfo::default(),
            queries: DeviceQueries::new(config.queries),
            health: Health::default(),
            pps_deadline: None,
            ams_open: false,
            caps_changed: false,
            alert_hold: None,
            battery_changes: 0,
            #[cfg(feature = "experimental-epr")]
            epr: false,
            #[cfg(feature = "experimental-epr")]
            epr_offer: None,
            #[cfg(feature = "experimental-epr")]
            epr_caps: EprCaps::new(),
            #[cfg(feature = "experimental-epr")]
            rdo_epr_capable: false,
            #[cfg(feature = "experimental-epr")]
            epr_keep_alive: None,
            vconn_source: false,
            cable_needs_soft_reset: false,
            #[cfg(feature = "experimental-epr")]
            vconn_released_at: None,
            cable_plug: None,
            cable_revision: SpecRevision::V3,
            cable_status: [None; 2],
            cable_hot: false,
            cable_status_due: None,
        };
        session.offer(config);
        session
    }

    /// What the cable carries, less while it is hot.
    fn cable_current(&self) -> Milliamps {
        let cable = self.cable.unwrap_or(DEFAULT_CURRENT);
        if self.cable_hot {
            cable.min(HOT_CABLE_CURRENT)
        } else {
            cable
        }
    }

    /// Builds the caps for the cable, the derating and the revision; an EPR
    /// source sets EPR Capable in the vSafe5V PDO (Table 6.8) and has its EPR
    /// PDOs.
    fn offer(&mut self, config: &SourceConfig) {
        self.caps = policy::offered_caps(config, self.cable_current(), self.derate, self.revision);
        #[cfg(feature = "experimental-epr")]
        {
            let current = self.offered_current(config);
            match &self.epr_offer {
                Some(offer) => {
                    if let Some(SourcePdo::Fixed(first)) = self.caps.first_mut() {
                        first.epr_capable = true;
                    }
                    self.epr_caps = epr::caps(offer, current);
                }
                None => self.epr_caps.clear(),
            }
        }
    }

    /// Whether the session is in EPR Mode; never without the feature.
    fn in_epr(&self) -> bool {
        #[cfg(feature = "experimental-epr")]
        return self.epr;
        #[cfg(not(feature = "experimental-epr"))]
        false
    }

    /// The deadline of SourceEPRKeepAliveTimer. Returns `None` while it does
    /// not run, and always without the feature.
    fn keep_alive(&self) -> Option<Instant> {
        #[cfg(feature = "experimental-epr")]
        return self.epr_keep_alive;
        #[cfg(not(feature = "experimental-epr"))]
        None
    }

    /// Whether the contract is still in the caps, in EPR Mode the EPR ones.
    fn still_offered(&self, contract: &SourceContract) -> bool {
        #[cfg(feature = "experimental-epr")]
        if self.epr {
            return epr::still_offered(contract, &self.caps, &self.epr_caps);
        }
        policy::still_offered(contract, &self.caps)
    }

    /// The EPR_Source_Capabilities data block: the SPR caps, zeros to
    /// position 7, the EPR PDOs (6.5.18).
    #[cfg(feature = "experimental-epr")]
    fn epr_caps_block(&self) -> crate::message::blocks::EprCapabilitiesBytes {
        let spr: heapless::Vec<u32, MAX_OBJECTS> = self.caps.iter().map(|pdo| pdo.bits()).collect();
        let epr: heapless::Vec<u32, { spec::EPR_PDOS }> =
            self.epr_caps.iter().map(|pdo| pdo.bits()).collect();
        epr_capabilities(&spr, &epr)
    }

    /// Takes a message of the sink into the session. The revision becomes the
    /// lowest common one: once the sink has spoken, everything sent uses it,
    /// and the caps lose their APDOs for a PD 2.0 sink. Revision 1.0 is
    /// deprecated (6.1.3): 2.0 is the lowest spoken. The message also restarts
    /// the PPS timer, a held Alert and the EPR keep-alive.
    fn heard(&mut self, config: &SourceConfig, message: &Message) {
        self.pd_connected = true;
        let common = self.revision.common(message.header().spec_revision());
        if common != self.revision {
            self.revision = common;
            self.offer(config);
        }
        if self.pps_deadline.is_some() {
            self.pps_deadline = Some(Instant::now() + PPS_TIMEOUT);
        }
        // A held Alert waits for the sink to go quiet: a phone that sends a
        // Request every 13 ms after dropping its load would meet our Alert,
        // then our Accept, and the session would end in a Hard Reset.
        if self.alert_hold.is_some() {
            self.alert_hold = Some(Instant::now() + CURRENT_LIMIT_ALERT_HOLD);
        }
        #[cfg(feature = "experimental-epr")]
        if self.epr_keep_alive.is_some() {
            self.epr_keep_alive = Some(Instant::now() + SOURCE_EPR_KEEP_ALIVE);
        }
    }

    /// The current of the caps: the config's maximum, cut to what the cable
    /// carries and the derating allows.
    fn offered_current(&self, config: &SourceConfig) -> Milliamps {
        policy::offered_current(config, self.cable_current(), self.derate)
    }

    /// The SPR PDP the caps offer, in EPR Mode the EPR one.
    fn present_pdp(&self, config: &SourceConfig) -> u32 {
        let current = self.offered_current(config);
        #[cfg(feature = "experimental-epr")]
        if let Some(offer) = self.epr_offer.as_ref().filter(|_| self.epr) {
            return epr::present_pdp(offer, current);
        }
        policy::present_pdp(config, current)
    }

    /// Whether the cable limits the offer: it carries less than the config's
    /// maximum current.
    fn cable_limited(&self, config: &SourceConfig) -> bool {
        self.cable.unwrap_or(DEFAULT_CURRENT) < config.max_current
    }

    /// Brings `status` to what the engine shows in `state`, in place: the
    /// device is copied only when it changed. The cable temperature is the
    /// highest of the plugs' readings that are known. Returns whether
    /// anything changed.
    fn update_status(&self, state: State, status: &mut SourceStatus) -> bool {
        let cable_temperature = self
            .cable_status
            .iter()
            .flatten()
            .filter_map(CableStatus::temperature)
            .max();
        // Not `||`: every field is brought up to date.
        update(&mut status.attached, Some(self.line))
            | update(&mut status.cable, self.cable)
            | update(&mut status.contract, self.contract)
            | update(&mut status.revision, Some(self.revision))
            | update(&mut status.state, state.public())
            | update_from(&mut status.device, &self.device)
            | update(&mut status.cable_plug, self.cable_plug)
            | update(&mut status.cable_temperature, cable_temperature)
            | update(&mut status.cable_hot, self.cable_hot)
            | update(&mut status.vconn_source, self.vconn_source)
            | update(&mut status.epr, self.in_epr())
    }

    /// Puts the session back to what it is after a Hard Reset: no contract,
    /// nothing learned about the sink, V3, no EPR Mode, caps offered again.
    fn after_hard_reset(&mut self, config: &SourceConfig, derate: Milliamps) {
        let fresh = Session::new(config, self.line, self.ra, derate);
        let old = core::mem::replace(self, fresh);
        // What a Hard Reset keeps; everything else starts over as at the
        // attach. 7.1.3.2: a Hard Reset exits EPR Mode, the plugs reset too and
        // Thermal Shutdown ends with it (Table 6.52), but the cable is not
        // discovered again. The counters of the Hard Resets go on.
        self.vbus_on_at = old.vbus_on_at;
        self.cable = old.cable;
        self.cable_plug = old.cable_plug;
        self.cable_revision = old.cable_revision;
        self.cable_status_due = old.cable_status_due;
        self.hard_reset_count = old.hard_reset_count;
        self.no_response = old.no_response;
        self.pd_connected = old.pd_connected;
        self.health = old.health;
        #[cfg(feature = "experimental-epr")]
        {
            self.epr_offer = old.epr_offer;
            self.vconn_released_at = old.vconn_released_at;
        }
        // The DFP is the VCONN source again (7.1.3.1), the plugs start over.
        self.vconn_source = self.ra;
        self.offer(config);
    }

    /// Whether the engine asks an active cable's plugs for Get_Status: it is
    /// the VCONN source, the cable answered in PD 3.x, and the queries ask for
    /// it.
    fn polls_cable(&self, config: &SourceConfig) -> bool {
        config.queries.cable_status
            && self.vconn_source
            && self.cable_revision.is_pd3()
            && self.cable_plug.is_some_and(|cable| cable.active)
    }
}

/// The state after a failed receive: a timeout is the engine's Hard Reset.
fn on_receive_error(error: ReceiveError, link: &SourceLink<impl RawMutex>) -> State {
    match error {
        ReceiveError::Timeout => hard_reset(link, SourceHardResetReason::NoAnswer),
        ReceiveError::Detached => State::Detached,
        ReceiveError::HardReset => State::HardReset { by_sink: true },
    }
}

/// The state after a message of the sink that broke an AMS: a Protocol Error
/// (9.2.5.1), unless the message is a Soft_Reset, which is accepted.
fn broken_ams(message: &Message) -> State {
    if message.is(ControlType::SoftReset) {
        State::AcceptSoftReset
    } else {
        State::SoftReset
    }
}

/// The state after a failed send.
fn on_send_error(error: SendError) -> State {
    match error {
        SendError::NotAttached => State::Detached,
        SendError::HardReset => State::HardReset { by_sink: true },
        // A Protocol Error inside an AMS (9.2.5.1); the first message of one
        // of ours goes through `Source::first_discarded`.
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

/// Starts the engine's own Hard Reset: reports `reason` in the events and
/// returns the state for it.
fn hard_reset(link: &SourceLink<impl RawMutex>, reason: SourceHardResetReason) -> State {
    link.report(SourceEvent::HardReset(reason));
    State::HardReset { by_sink: false }
}
