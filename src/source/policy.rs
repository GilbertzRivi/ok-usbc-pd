//! What the source offers and accepts, and what it says about itself: pure
//! functions of the config, the session and the supervisor's telemetry.
//!
//! The capabilities offered (6.4.1.1, 6.4.1.3, Tables 6.8 to 6.15), in EPR
//! Mode as EPR_Source_Capabilities (6.5.18, Tables 3.5, 3.6, 6.16), the
//! check of a Request or an EPR_Request against them (6.4.2, 7.30.3, Tables
//! 6.19, 6.21, 6.22), the time the supply has for a transition (Tables 4.6
//! to 4.8), and the answers the source builds: Status (Table 6.51),
//! PPS_Status (Table 6.58), Source_Capabilities_Extended (Table 6.50),
//! Manufacturer_Info (Table 6.57), Source_Info (6.4.10) and the replies to
//! Vendor_Defined messages (6.4.12).
//!
//! Gated by the `source` feature.

use embassy_time::Duration;
use heapless::Vec;

use super::config::SourceConfig;
use crate::answer;
pub use crate::answer::VdmAction;
use crate::message::MAX_OBJECTS;
use crate::message::Message;
use crate::message::blocks::{
    ManufacturerInfo, PpsStatus, SourceCapabilitiesExtended, Status, Temperature, status as flags,
};
use crate::message::header::{Sender, SpecRevision};
use crate::message::objects::{SourceInfo, alert};
use crate::message::pdo::{FixedSupply, Pps, SourcePdo, SprAvs};
use crate::message::rdo::Request;
use crate::message::rdo::RequestedPower;
use crate::power::{FaultKind, PowerRequest, Telemetry, ThermalState};
use crate::spec::{self, AVS_SMALL_STEP, PPS_SMALL_STEP};
use crate::units::{Milliamps, Millivolts, Milliwatts};

/// The PDOs of one Source_Capabilities message, up to `MAX_OBJECTS`.
pub type Caps = Vec<SourcePdo, MAX_OBJECTS>;

/// Rp at 3 A advertises this at vSafe5V before any contract, and a cable
/// without an e-marker carries at most this much.
pub const DEFAULT_CURRENT: Milliamps = spec::DEFAULT_CURRENT;

/// The voltage of the vSafe5V PDO, and of the supply from the attach to the
/// first contract.
pub const SAFE_5V: Millivolts = spec::VSAFE_5V;

/// vPpsShutdown (Table 4.6): 85-95 % of the APDO's minimum voltage, here
/// 90 % of the 5 V every PPS APDO starts at (Table 4.2).
const PPS_SHUTDOWN: Millivolts = Millivolts(4500);

/// The timing of a transition (Tables 4.6, 4.7, 4.8): how long the supply has,
/// the deadline of its power request. Within one APDO a step of at most
/// vPpsSmallStep (500 mV) or vAvsSmallStep (1 V) has tPpsSrcTransSmall
/// (25 ms) or tAvsSrcTransSmall (50 ms), a larger PPS step
/// tPpsSrcTransLarge (275 ms). Any other transition has tSrcReady (285 ms)
/// from the end of tSrcTransition: with it that is under tSrcTransReq
/// (325 ms). tAvsSrcTransLarge (700 ms) is past the sink's tPSTransition
/// (450 ms) and gets tSrcReady too. vSafe5V on has tSrcTurnOn (275 ms).
///
/// This one is tPpsSrcTransSmall: the time for a small PPS step.
const PPS_SRC_TRANS_SMALL: Duration = Duration::from_millis(25);
/// tAvsSrcTransSmall: the time for a small step within an AVS APDO.
const AVS_SRC_TRANS_SMALL: Duration = Duration::from_millis(50);
/// tPpsSrcTransLarge: the time for a larger PPS step.
const PPS_SRC_TRANS_LARGE: Duration = Duration::from_millis(275);
/// tSrcReady: the time for any other transition in SPR Mode.
const SRC_READY: Duration = Duration::from_millis(285);
/// tSrcTurnOn: the time to bring VBUS to vSafe5V.
pub(crate) const SRC_TURN_ON: Duration = Duration::from_millis(spec::SRC_TURN_ON_MAX_MS);
/// tSrcReady in EPR Mode (Table 4.6): 720 ms for any transition that begins
/// or ends in EPR Mode, within the EPR sink's tPSTransition (830 ms at
/// least).
const SRC_READY_EPR: Duration = Duration::from_millis(720);
/// tAvsSrcTransLarge (Table 4.6): the time for a large step within an AVS
/// APDO. Used in EPR Mode only; in SPR Mode a large step gets tSrcReady.
const AVS_SRC_TRANS_LARGE: Duration = Duration::from_millis(700);

/// The current of the caps, SPR and EPR: the config's maximum, cut to what the
/// cable carries and what the supervisor allows.
pub(crate) fn offered_current(
    config: &SourceConfig,
    cable: Milliamps,
    derate: Milliamps,
) -> Milliamps {
    config.max_current.min(cable).min(derate)
}

/// What the converter can give, capped at what the cable carries and what
/// the supervisor allows. APDOs only for a PD 3.x sink, in the order PD 3.2
/// wants: fixed PDOs, the SPR AVS APDO, then the PPS APDO. The AVS tiers
/// carry the current of the 15 V and 20 V fixed PDOs (Table 6.15), the
/// second tier 0 without a 20 V one.
pub fn offered_caps(
    config: &SourceConfig,
    cable: Milliamps,
    derate: Milliamps,
    revision: SpecRevision,
) -> Caps {
    let current = offered_current(config, cable, derate);
    let mut caps = Caps::new();
    for (index, &voltage) in config.fixed.iter().enumerate() {
        // The device flags only in the vSafe5V PDO (Tables 6.8 and 6.10).
        let first = index == 0;
        let fixed = FixedSupply {
            voltage,
            max_current: current,
            dual_role_power: false,
            usb_suspend_supported: false,
            unconstrained_power: first && config.unconstrained_power,
            usb_communications_capable: false,
            dual_role_data: false,
            unchunked_extended_messages: false,
            // Set by the engine for an EPR source (Table 6.8).
            epr_capable: false,
            peak_current: 0,
        };
        // Fits: the config is validated to at most 7 PDOs.
        let _ = caps.push(SourcePdo::Fixed(fixed));
    }
    if revision.is_pd3() {
        if config.avs {
            let to_20v = config.fixed.contains(&spec::SPR_MAX_VOLTAGE);
            let _ = caps.push(SourcePdo::SprAvs(SprAvs {
                max_current_15v: current,
                max_current_20v: if to_20v { current } else { Milliamps(0) },
                peak_current: 0,
            }));
        }
        if let Some(range) = config.pps {
            let _ = caps.push(SourcePdo::Pps(Pps {
                min_voltage: range.min,
                max_voltage: range.max,
                max_current: current,
                power_limited: false,
            }));
        }
    }
    caps
}

/// The kind of PDO a contract was taken from.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SourceContractKind {
    /// A Fixed Supply PDO, SPR or EPR.
    Fixed,
    /// The SPR Programmable Power Supply APDO.
    Pps,
    /// The SPR Adjustable Voltage Supply APDO.
    Avs,
    /// The EPR Adjustable Voltage Supply APDO.
    EprAvs,
}

/// An Explicit Contract as the source holds it: a Request that the source
/// accepted, read against the PDO it points at.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SourceContract {
    /// The kind of the PDO the Request points at.
    pub kind: SourceContractKind,
    /// The Object Position of the Request: 1 is the first PDO.
    pub position: u8,
    /// The fixed PDO's voltage, or for PPS and AVS the output voltage the
    /// Request asked for.
    pub voltage: Millivolts,
    /// The most the sink will draw (Tables 6.19, 6.21, 6.22).
    pub operating: Milliamps,
    /// The current the supervisor holds the sink to: the Operating Current,
    /// or for a PD 2.0 sink on a fixed PDO its Maximum Operating Current.
    /// For PPS it is the Current Limit.
    pub limit: Milliamps,
    /// Negotiated in EPR Mode with an EPR_Request, for an SPR or an EPR
    /// PDO: its transitions have the EPR times (Table 4.6).
    pub epr: bool,
}

impl SourceContract {
    /// The request for this contract after `previous` (`None` for vSafe5V).
    pub fn power_request(&self, previous: Option<&SourceContract>) -> PowerRequest {
        PowerRequest::Set {
            voltage: self.voltage,
            current: self.limit,
            pps: (self.kind == SourceContractKind::Pps).then_some(PPS_SHUTDOWN),
            within: self.transition_time(previous),
        }
    }

    /// The time the supply has to go from `previous` (`None` for vSafe5V) to
    /// this contract. Within one PPS or AVS APDO it is tPpsSrcTransSmall
    /// (25 ms), tAvsSrcTransSmall (50 ms) or tPpsSrcTransLarge (275 ms); any
    /// other transition has tSrcReady (285 ms). A transition that begins or
    /// ends in EPR Mode has tSrcReady 720 ms, a large step within the EPR
    /// AVS APDO tAvsSrcTransLarge (700 ms).
    pub fn transition_time(&self, previous: Option<&SourceContract>) -> Duration {
        let epr = self.epr || previous.is_some_and(|previous| previous.epr);
        let src_ready = if epr { SRC_READY_EPR } else { SRC_READY };
        let Some(previous) = previous.filter(|previous| previous.same_apdo(self)) else {
            return src_ready;
        };
        let step = self.voltage.0.abs_diff(previous.voltage.0);
        match self.kind {
            SourceContractKind::Pps if step <= PPS_SMALL_STEP.0 => PPS_SRC_TRANS_SMALL,
            SourceContractKind::Pps => PPS_SRC_TRANS_LARGE,
            SourceContractKind::Avs | SourceContractKind::EprAvs if step <= AVS_SMALL_STEP.0 => {
                AVS_SRC_TRANS_SMALL
            }
            SourceContractKind::Avs | SourceContractKind::EprAvs if epr => AVS_SRC_TRANS_LARGE,
            SourceContractKind::Avs | SourceContractKind::EprAvs | SourceContractKind::Fixed => {
                src_ready
            }
        }
    }

    /// Whether the contract is on an SPR PDO or APDO (object position 1 to 7),
    /// the only one EPR Mode may be exited in (7.30.7.1).
    pub const fn is_spr(&self) -> bool {
        Request::is_spr_position(self.position)
    }

    /// Whether `other` is a contract on the same PPS or AVS APDO, so a move
    /// between the two stays within it: no tSrcTransition (Table 7.9).
    pub fn same_apdo(&self, other: &SourceContract) -> bool {
        self.position == other.position
            && self.kind != SourceContractKind::Fixed
            && self.kind == other.kind
    }
}

/// The contract a Request asks for, if the PDO it points at can give it, read
/// by the rules of the sink's revision. PD 3.x deprecates GiveBack and Maximum
/// Operating Current (Table 6.19): the Operating Current is the most the sink
/// draws. A PD 2.0 sink still means them: Maximum Operating Current is what it
/// may draw, over the offer only with Capability Mismatch, and with GiveBack it
/// is the minimum instead. GotoMin is never sent. Returns `None` if no PDO is
/// at the Request's position or the PDO cannot give it.
pub fn contract(
    request: &Request,
    caps: &[SourcePdo],
    revision: SpecRevision,
) -> Option<SourceContract> {
    // Position 0 wraps to past the end.
    let pdo = caps.get(usize::from(request.position()).wrapping_sub(1))?;
    contract_for(request, pdo, false, revision)
}

/// The contract `request` makes on `pdo`, the PDO at its position; `epr` for an
/// EPR_Request in EPR Mode. Returns `None` if `pdo` cannot give it.
pub(crate) fn contract_for(
    request: &Request,
    pdo: &SourcePdo,
    epr: bool,
    revision: SpecRevision,
) -> Option<SourceContract> {
    let position = request.position();
    let (kind, voltage, operating, limit) = match (pdo, request.power()) {
        (
            SourcePdo::Fixed(fixed),
            RequestedPower::Fixed {
                operating,
                max_operating,
            },
        ) if !revision.is_pd3() => {
            let give_back = request.has(Request::GIVE_BACK);
            let mismatch = request.has(Request::CAPABILITY_MISMATCH);
            if max_operating > fixed.max_current && !mismatch {
                return None;
            }
            let limit = if give_back {
                operating
            } else {
                max_operating.min(fixed.max_current)
            };
            (SourceContractKind::Fixed, fixed.voltage, operating, limit)
        }
        (SourcePdo::Fixed(fixed), RequestedPower::Fixed { operating, .. }) => (
            SourceContractKind::Fixed,
            fixed.voltage,
            operating,
            operating,
        ),
        (SourcePdo::Pps(pps), RequestedPower::Pps { voltage, current }) => {
            if !(pps.min_voltage..=pps.max_voltage).contains(&voltage) {
                return None;
            }
            (
                SourceContractKind::Pps,
                voltage,
                current,
                pps.max_current.min(current),
            )
        }
        (SourcePdo::SprAvs(avs), RequestedPower::Avs { voltage, current }) => {
            if voltage.0 % spec::AVS_RDO_VOLTAGE_STEP != 0 {
                return None;
            }
            let tier = avs.current_at(voltage)?;
            if current > tier {
                return None;
            }
            (SourceContractKind::Avs, voltage, current, current)
        }
        #[cfg(feature = "experimental-epr")]
        (SourcePdo::EprAvs(avs), RequestedPower::Avs { voltage, current }) => {
            if voltage.0 % spec::AVS_RDO_VOLTAGE_STEP != 0 {
                return None;
            }
            let most = avs.current_at(voltage)?;
            if current > most {
                return None;
            }
            (SourceContractKind::EprAvs, voltage, current, current)
        }
        _ => return None,
    };
    let offered = match pdo {
        SourcePdo::Fixed(fixed) => fixed.max_current,
        SourcePdo::Pps(pps) => pps.max_current,
        _ => operating,
    };
    (operating <= offered).then_some(SourceContract {
        kind,
        position,
        voltage,
        operating,
        limit,
        epr,
    })
}

/// Whether a contract stays valid: the PDO it was taken from is still offered
/// with at least its current.
pub fn still_offered(contract: &SourceContract, caps: &[SourcePdo]) -> bool {
    // Position 0 wraps to past the end.
    caps.get(usize::from(contract.position).wrapping_sub(1))
        .is_some_and(|pdo| still_offered_pdo(contract, pdo))
}

/// Whether `pdo`, the PDO at the contract's position, still offers the
/// contract: `still_offered` for one PDO.
pub(crate) fn still_offered_pdo(contract: &SourceContract, pdo: &SourcePdo) -> bool {
    match (pdo, contract.kind) {
        (SourcePdo::Fixed(fixed), SourceContractKind::Fixed) => {
            fixed.voltage == contract.voltage && fixed.max_current >= contract.operating
        }
        (SourcePdo::Pps(pps), SourceContractKind::Pps) => pps.max_current >= contract.operating,
        (SourcePdo::SprAvs(avs), SourceContractKind::Avs) => avs
            .current_at(contract.voltage)
            .is_some_and(|tier| tier >= contract.operating),
        #[cfg(feature = "experimental-epr")]
        (SourcePdo::EprAvs(avs), SourceContractKind::EprAvs) => avs
            .current_at(contract.voltage)
            .is_some_and(|most| most >= contract.operating),
        _ => false,
    }
}

/// The PDP the caps offer now: the highest fixed voltage at the offered
/// current, at most the configured PDP.
pub fn present_pdp(config: &SourceConfig, current: Milliamps) -> u32 {
    let voltage = config.fixed.last().map_or(0, |voltage| voltage.0);
    (spec::power_of(voltage, current.0) / spec::MW_PER_W).min(config.pdp)
}

/// What a VDM from the sink gets back: the identity for Discover Identity, a
/// NAK for every other structured request.
pub fn vdm_action(request: &Message, config: &SourceConfig, revision: SpecRevision) -> VdmAction {
    let sender = Sender::SOURCE_DFP;
    answer::vdm_action(request, sender, revision, |version| {
        Message::discover_identity_ack_unchecked(&config.identity, version, sender, revision)
    })
}

/// The Source_Capabilities_Extended data block (Table 6.50) from the config
/// and `pdp` in W, which goes into the SPR Source PDP Rating (at most 100 W,
/// the rest is invalid). The fields the source does not support are 0; the
/// EPR Source PDP Rating is 0 (the engine puts an EPR source's in).
pub fn source_capabilities_extended(config: &SourceConfig, pdp: u32) -> SourceCapabilitiesExtended {
    SourceCapabilitiesExtended {
        vid: config.identity.vid,
        pid: config.identity.pid,
        xid: config.identity.xid,
        fw_version: config.fw_version,
        hw_version: config.hw_version,
        // 150 mA/us load step, 25 % IoC.
        voltage_regulation: 0,
        // Not supported.
        holdup_time: 0,
        compliance: 0,
        touch_current: 0,
        peak_current: [0; 3],
        // IEC 60950-1.
        touch_temp: 0,
        // An external supply (bit 0), unconstrained as the vSafe5V PDO says
        // (bit 1), no battery (bit 2).
        source_inputs: 0b001 | u8::from(config.unconstrained_power) << 1,
        batteries: 0,
        spr_pdp: pdp.min(u32::from(spec::SPR_MAX_PDP)) as u8,
        // Set by the engine for an EPR source.
        epr_pdp: 0,
    }
}

/// The Temperature flags for the supervisor's thermal state: Unknown is
/// NotSupported.
pub fn temperature(thermal: ThermalState) -> Temperature {
    match thermal {
        ThermalState::Unknown => Temperature::NotSupported,
        ThermalState::Normal => Temperature::Normal,
        ThermalState::Warning => Temperature::Warning,
        ThermalState::Overheated => Temperature::Overheated,
    }
}

/// The Status Data Block (Table 6.51) from the supervisor's last reading:
/// `events` are the sticky event flags, and `cable_limited` sets Power Limited
/// by cable.
pub fn status(telemetry: Option<Telemetry>, events: u8, cable_limited: bool) -> Status {
    let thermal = telemetry.map_or(ThermalState::Unknown, |t| t.thermal);
    // Whole degrees; below 2 C has a code of its own.
    let internal_temp = telemetry
        .and_then(|t| t.temperature)
        .map_or(flags::TEMP_NOT_SUPPORTED, |deci| {
            (deci.0 / 10).clamp(i32::from(flags::TEMP_BELOW_2C), i32::from(u8::MAX)) as u8
        });
    let derated = matches!(thermal, ThermalState::Warning | ThermalState::Overheated);
    // Over-temperature in the temperature status requires the OTP event.
    let events = if thermal == ThermalState::Overheated {
        events | flags::EVENT_OTP
    } else {
        events
    };
    let mut power_status = 0;
    if cable_limited {
        power_status |= flags::POWER_LIMITED_BY_CABLE;
    }
    if derated {
        power_status |= flags::POWER_LIMITED_BY_TEMPERATURE;
    }
    Status {
        internal_temp,
        // External power, AC.
        present_input: 0b110,
        present_battery_input: 0,
        event_flags: events,
        temperature_status: temperature(thermal).flag(),
        power_status,
        // Not supported.
        power_state_change: 0,
    }
}

/// PPS Status Data Block (Table 6.58) from the supervisor's last reading: the
/// VBUS voltage, the load current (`None` without a sensor), the temperature
/// flags, and whether the source is in Current Limit mode (`current_limited`).
/// Without telemetry the voltage and current are `None`.
pub fn pps_status(telemetry: Option<Telemetry>, current_limited: bool) -> PpsStatus {
    PpsStatus {
        output_voltage: telemetry.map(|t| t.vbus),
        output_current: telemetry.and_then(|t| t.current),
        temperature: temperature(telemetry.map_or(ThermalState::Unknown, |t| t.thermal)),
        current_limited,
    }
}

/// Manufacturer_Info for the port; anything else is a target we do not have.
pub fn manufacturer_info(request: &[u8], config: &SourceConfig) -> ManufacturerInfo {
    answer::manufacturer_info(request, &config.identity, &config.manufacturer)
}

/// One port, so the power is guaranteed and does not depend on other ports.
/// The Port Maximum PDP is `config.pdp`; an EPR source's engine puts in
/// its EPR PDP (3.2.5.3).
pub fn source_info(config: &SourceConfig, present_pdp: u32) -> SourceInfo {
    let maximum = Milliwatts(config.pdp * spec::MW_PER_W);
    let present = Milliwatts(present_pdp * spec::MW_PER_W);
    SourceInfo {
        maximum_pdp: maximum,
        present_pdp: present,
        reported_pdp: present,
        guaranteed_pdp: maximum,
        dps: false,
    }
}

/// Event flags for our Status, and the Alert not sent yet for them.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Health {
    /// The sticky event flags for the Status block (Table 6.51, byte 3),
    /// until `take_events` reads them.
    pub events: u8,
    /// The Type of Alert bits (Table 6.25) not yet sent in an Alert.
    pub alert: u8,
    /// The supply is in Current Limit mode, as last reported by
    /// `current_limit`.
    pub current_limited: bool,
}

impl Health {
    /// Records a supply fault: the event flag and the Alert bit for an
    /// overcurrent, overvoltage or overtemperature. `FaultKind::Other` sets
    /// nothing.
    pub fn fault(&mut self, kind: FaultKind) {
        match kind {
            FaultKind::Overcurrent => {
                self.events |= flags::EVENT_OCP;
                self.alert |= alert::OCP;
            }
            FaultKind::Overvoltage => {
                self.events |= flags::EVENT_OVP;
                self.alert |= alert::OVP;
            }
            FaultKind::Overtemperature => {
                self.events |= flags::EVENT_OTP;
                self.alert |= alert::OTP;
            }
            FaultKind::Other => {}
        }
    }

    /// Sets whether Current Limit mode is active. A change sets the
    /// Operating Condition Change Alert bit.
    pub fn current_limit(&mut self, active: bool) {
        if self.current_limited != active {
            self.current_limited = active;
            self.alert |= alert::OPERATING_CONDITION_CHANGE;
        }
    }

    /// Returns the event flags for a Status and clears the sticky ones; Current
    /// Limit mode is added live.
    pub fn take_events(&mut self) -> u8 {
        let live = if self.current_limited {
            flags::EVENT_CURRENT_LIMIT
        } else {
            0
        };
        let events = self.events | live;
        self.events = 0;
        events
    }
}
