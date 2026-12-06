//! What the sink asks for and what it says about itself: pure functions of
//! the config, the source's capabilities and what downstream wants.

use heapless::Vec;

use super::config::SinkConfig;
use super::power::SinkDraw;
use crate::answer;
pub use crate::answer::VdmAction;
use crate::message::MAX_OBJECTS;
use crate::message::Message;
use crate::message::blocks::{ManufacturerInfo, SinkCapabilitiesExtended};
use crate::message::header::{DataType, Sender, SpecRevision};
use crate::message::pdo::{SinkPdo, SourcePdo};
use crate::message::rdo::{Request, RequestedPower};
use crate::port::RpCurrent;
use crate::spec::{
    AVS_RDO_VOLTAGE_STEP, AVS_SMALL_STEP, CURRENT_UNIT_10MA, CURRENT_UNIT_50MA, EPR_PDOS,
    FIRST_EPR_POSITION, PPS_RDO_VOLTAGE_UNIT, PPS_SMALL_STEP, VSAFE_5V,
};
use crate::units::{Milliamps, Millivolts};

/// The PDOs of a Source_Capabilities message as the sink keeps them (at most
/// 7, `MAX_OBJECTS`), in the source's order: object position 1 first.
pub type SourceCaps = Vec<SourcePdo, MAX_OBJECTS>;

/// The Version field of Sink_Capabilities_Extended: 1 is version 1.0 (Table
/// 6.61).
const SKEDB_VERSION: u8 = 1;
/// The Sink Modes bit that says PPS charging is supported: bit 0.
const SINK_MODE_PPS: u8 = 1 << 0;
/// The Sink Modes bit that says AVS is supported: bit 5.
const SINK_MODE_AVS: u8 = 1 << 5;

/// The Port Power Role and Port Data Role in the header of every message the
/// sink sends: Sink and UFP.
const SENDER: Sender = Sender::SINK_UFP;

/// What downstream wants from the source's capabilities. [`choose`] turns it
/// into a Request.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Want {
    /// A Fixed PDO of this voltage at this current; vSafe5V when the source
    /// has none (with Capability Mismatch).
    Fixed {
        /// The Fixed PDO's voltage.
        voltage: Millivolts,
        /// The current wanted, rounded down to 10 mA (Table 6.19). The
        /// Request never asks for more than the PDO's maximum current:
        /// asking for more sets Capability Mismatch.
        current: Milliamps,
    },
    /// This output voltage from a PPS APDO that covers it, the current its
    /// limit; vSafe5V when none does (with Capability Mismatch).
    Pps {
        /// The output voltage, rounded down to 20 mV (Table 6.21).
        voltage: Millivolts,
        /// The current limit wanted, rounded down to 50 mA (Table 6.21).
        /// The Request never asks for more than the APDO's maximum current:
        /// asking for more sets Capability Mismatch.
        current: Milliamps,
    },
    /// The Fixed PDO with the most power up to this voltage, at its full
    /// current; of two with the same power the lower voltage. In EPR Mode
    /// the EPR Fixed PDOs count too.
    MostPower {
        /// The highest Fixed PDO voltage considered, inclusive. Below 5 V the
        /// vSafe5V PDO is taken.
        max_voltage: Millivolts,
    },
    /// This output voltage from an AVS APDO that covers it: the SPR AVS
    /// APDO (9 V to 20 V, Table 6.15) or, in EPR Mode, the EPR AVS APDO
    /// (15 V up, at most PDP / voltage, Table 6.16); the first of them by
    /// object position. vSafe5V when none does (with Capability Mismatch).
    Avs {
        /// The output voltage, rounded down to 100 mV (Table 6.22).
        voltage: Millivolts,
        /// The most the load draws, rounded down to 50 mA (Table 6.22). The
        /// Request never asks for more than the APDO gives at the voltage:
        /// asking for more sets Capability Mismatch.
        current: Milliamps,
    },
}

/// The kind of supply a contract is on.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SinkContractKind {
    /// A Fixed Supply PDO, requested with a Fixed RDO (Table 6.19).
    Fixed,
    /// A PPS APDO, requested with a Programmable RDO (Table 6.21).
    Pps,
    /// An SPR or EPR AVS APDO, requested with an AVS RDO (Table 6.22).
    Avs,
}

/// An Explicit Contract as the sink holds it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SinkContract {
    /// The kind of PDO the contract is on.
    pub kind: SinkContractKind,
    /// The object position of the PDO in the source's capabilities: 1 is the
    /// first PDO.
    pub position: u8,
    /// The Fixed PDO's voltage, or the PPS output voltage requested.
    pub voltage: Millivolts,
    /// The most the sink draws: the Operating Current, or for PPS the
    /// Current Limit.
    pub current: Milliamps,
    /// Negotiated in EPR Mode with an EPR_Request (7.30.3), on an SPR or an
    /// EPR PDO. `choose` leaves it `false`; the engine sets it in EPR Mode.
    pub epr: bool,
}

impl SinkContract {
    /// Whether the contract is on an SPR PDO or APDO (object position 1 to 7),
    /// the only contract EPR Mode may be exited in (7.30.7.1).
    pub const fn is_spr(&self) -> bool {
        Request::is_spr_position(self.position)
    }
}

/// A Request and the contract it makes once the source accepts it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Choice {
    /// The Request to send.
    pub request: Request,
    /// The contract the Request makes.
    pub contract: SinkContract,
    /// The PDO the Request points at, as the source advertised it: the copy
    /// an EPR_Request carries (Figure 6.3).
    pub pdo: SourcePdo,
}

/// The Request for what the sink wants from these caps. Returns `None` if the
/// caps have no vSafe5V Fixed PDO: nothing to fall back on. 6.4.1.1 puts it
/// first; a source that puts it elsewhere still gets asked for it there.
pub fn choose(caps: &[SourcePdo], want: &Want, config: &SinkConfig) -> Option<Choice> {
    choose_in(caps, &[], want, config, false)
}

/// The PDOs of the caps with their object positions: the SPR ones from 1,
/// the EPR ones from 8 (6.5.18).
fn positioned<'c>(
    spr: &'c [SourcePdo],
    epr: &'c [SourcePdo],
) -> impl Iterator<Item = (u8, SourcePdo)> + 'c {
    let spr = spr.iter().take(MAX_OBJECTS).zip(1..);
    let epr = epr.iter().take(EPR_PDOS).zip(FIRST_EPR_POSITION..);
    spr.chain(epr).map(|(pdo, position)| (position, *pdo))
}

/// What an AVS APDO gives at `voltage`, by the APDO's own rule
/// (`SprAvs::current_at`, `EprAvs::current_at`). Returns `None` if `pdo` is
/// no AVS APDO or does not cover `voltage`.
fn avs_current(pdo: &SourcePdo, voltage: Millivolts) -> Option<Milliamps> {
    match pdo {
        SourcePdo::SprAvs(avs) => avs.current_at(voltage),
        SourcePdo::EprAvs(avs) => avs.current_at(voltage),
        _ => None,
    }
}

/// Picks the Request as `choose` does, over the SPR caps and, in EPR Mode, the
/// EPR PDOs from position 8. `epr_capable` sets EPR Capable in the RDO
/// (6.4.2.1.10). Returns `None` if the SPR caps have no vSafe5V Fixed PDO.
pub(crate) fn choose_in(
    caps: &[SourcePdo],
    epr: &[SourcePdo],
    want: &Want,
    config: &SinkConfig,
    epr_capable: bool,
) -> Option<Choice> {
    let fixed = |voltage: Millivolts| {
        positioned(caps, epr).find_map(|(position, pdo)| match pdo {
            SourcePdo::Fixed(fixed) if fixed.voltage == voltage => Some((position, fixed)),
            _ => None,
        })
    };
    // vSafe5V is an SPR PDO.
    let (safe_position, safe) =
        fixed(VSAFE_5V).filter(|(position, _)| *position < FIRST_EPR_POSITION)?;
    let fallback = |current: Milliamps| {
        (
            safe_position,
            SinkContractKind::Fixed,
            safe.voltage,
            current.min(safe.max_current),
            true,
        )
    };
    let (position, kind, voltage, current, mismatch) = match *want {
        Want::Fixed { voltage, current } => match fixed(voltage) {
            Some((position, pdo)) => (
                position,
                SinkContractKind::Fixed,
                voltage,
                current.min(pdo.max_current),
                current > pdo.max_current,
            ),
            None => fallback(current),
        },
        Want::Pps { voltage, current } => {
            let voltage = Millivolts(voltage.0 / PPS_RDO_VOLTAGE_UNIT * PPS_RDO_VOLTAGE_UNIT);
            let apdo = positioned(caps, epr).find_map(|(position, pdo)| match pdo {
                SourcePdo::Pps(pps) if (pps.min_voltage..=pps.max_voltage).contains(&voltage) => {
                    Some((position, pps))
                }
                _ => None,
            });
            match apdo {
                Some((position, pps)) => {
                    let limit = current.min(pps.max_current);
                    (
                        position,
                        SinkContractKind::Pps,
                        voltage,
                        Milliamps(limit.0 / CURRENT_UNIT_50MA * CURRENT_UNIT_50MA),
                        current > pps.max_current,
                    )
                }
                None => fallback(current),
            }
        }
        Want::Avs { voltage, current } => {
            let voltage = Millivolts(voltage.0 / AVS_RDO_VOLTAGE_STEP * AVS_RDO_VOLTAGE_STEP);
            let apdo = positioned(caps, epr)
                .find_map(|(position, pdo)| Some((position, avs_current(&pdo, voltage)?)));
            match apdo {
                Some((position, available)) => {
                    let limit = current.min(available);
                    (
                        position,
                        SinkContractKind::Avs,
                        voltage,
                        Milliamps(limit.0 / CURRENT_UNIT_50MA * CURRENT_UNIT_50MA),
                        current > available,
                    )
                }
                None => fallback(current),
            }
        }
        Want::MostPower { max_voltage } => {
            let (position, best) = positioned(caps, epr)
                .filter_map(|(position, pdo)| match pdo {
                    SourcePdo::Fixed(fixed) if fixed.voltage <= max_voltage => {
                        Some((position, fixed))
                    }
                    _ => None,
                })
                // A tie goes to the lower voltage.
                .max_by_key(|(_, fixed)| {
                    (
                        fixed.voltage.0 * fixed.max_current.0,
                        core::cmp::Reverse(fixed.voltage),
                    )
                })
                .unwrap_or((safe_position, safe));
            (
                position,
                SinkContractKind::Fixed,
                best.voltage,
                best.max_current,
                false,
            )
        }
    };
    // The contract holds what the RDO can carry.
    let current = match kind {
        SinkContractKind::Fixed => Milliamps(current.0 / CURRENT_UNIT_10MA * CURRENT_UNIT_10MA),
        SinkContractKind::Pps | SinkContractKind::Avs => current,
    };
    let power = match kind {
        SinkContractKind::Fixed => RequestedPower::Fixed {
            operating: current,
            max_operating: current,
        },
        SinkContractKind::Pps => RequestedPower::Pps { voltage, current },
        SinkContractKind::Avs => RequestedPower::Avs { voltage, current },
    };
    let mut flags = 0;
    if mismatch {
        flags |= Request::CAPABILITY_MISMATCH;
    }
    if config.usb_communications_capable {
        flags |= Request::USB_COMMUNICATIONS_CAPABLE;
    }
    if config.no_usb_suspend {
        flags |= Request::NO_USB_SUSPEND;
    }
    if epr_capable {
        flags |= Request::EPR_CAPABLE;
    }
    let pdo = positioned(caps, epr)
        .find(|(at, _)| *at == position)
        .map_or(SourcePdo::Fixed(safe), |(_, pdo)| pdo);
    Some(Choice {
        request: Request::new(position, power, flags),
        contract: SinkContract {
            kind,
            position,
            voltage,
            current,
            epr: false,
        },
        pdo,
    })
}

/// Whether the load goes to Sink Standby for the change from `old` to `new`
/// (4.2.3): before a positive voltage transition of a Fixed supply, or of PPS
/// by more than vPpsSmallStep or AVS by more than vAvsSmallStep; not for
/// negative ones nor for small steps within the APDO. Without a contract the
/// sink is at vSafe5V.
pub fn needs_standby(old: Option<&SinkContract>, new: &SinkContract) -> bool {
    let from = old.map_or(VSAFE_5V, |old| old.voltage);
    if new.voltage <= from {
        return false;
    }
    let small_step = old.is_some_and(|old| {
        let step = match new.kind {
            SinkContractKind::Pps => PPS_SMALL_STEP,
            SinkContractKind::Avs => AVS_SMALL_STEP,
            SinkContractKind::Fixed => return false,
        };
        old.kind == new.kind && old.position == new.position && new.voltage.0 - from.0 <= step.0
    });
    !small_step
}

/// Decides what the load may draw from the Accept to the PS_RDY. Sink Standby
/// before a positive transition (4.2.3); a lower current within
/// tSnkNewPower of the Accept, at the old voltage (4.5, Figure 4.20), since
/// the source may lower its limit before the PS_RDY. Returns `None` if the draw
/// stays as it was. Without a contract the sink draws what the source's Rp
/// offers.
pub fn draw_on_accept(
    old: Option<&SinkContract>,
    rp: RpCurrent,
    new: &SinkContract,
) -> Option<SinkDraw> {
    if needs_standby(old, new) {
        return Some(SinkDraw::Standby);
    }
    let (voltage, current) =
        old.map_or((VSAFE_5V, rp.milliamps()), |old| (old.voltage, old.current));
    (new.current < current).then_some(SinkDraw::Contract {
        voltage,
        current: new.current,
    })
}

/// The source's caps as the sink keeps them: up to 7 PDOs.
pub fn source_caps(message: &Message) -> SourceCaps {
    message.objects().map(SourcePdo::from_bits).collect()
}

/// The Sink_Capabilities message with the config's PDOs, in the config's
/// order, at `revision`.
pub fn sink_capabilities(config: &SinkConfig, revision: SpecRevision) -> Message {
    let objects: Vec<u32, MAX_OBJECTS> = config.pdos.iter().map(|pdo| pdo.bits()).collect();
    Message::data_unchecked(DataType::SinkCapabilities, SENDER, revision, &objects)
}

/// The Sink_Capabilities_Extended block (Table 6.61) of the config: its
/// identity, versions and SPR PDP. Sink Modes says whether PPS charging and
/// AVS are supported (the config has a PPS or an SPR AVS PDO); the EPR PDP
/// fields are 0 (an EPR sink's engine puts its own in).
pub fn sink_capabilities_extended(config: &SinkConfig) -> SinkCapabilitiesExtended {
    let pps = config.pdos.iter().any(|pdo| matches!(pdo, SinkPdo::Pps(_)));
    let avs = config
        .pdos
        .iter()
        .any(|pdo| matches!(pdo, SinkPdo::SprAvs(_)));
    SinkCapabilitiesExtended {
        vid: config.identity.vid,
        pid: config.identity.pid,
        xid: config.identity.xid,
        fw_version: config.fw_version,
        hw_version: config.hw_version,
        version: SKEDB_VERSION,
        // 150 mA/us, no overload.
        load_step: 0,
        load_characteristics: 0,
        compliance: 0,
        // No applicable standard.
        touch_temp: 0,
        battery_info: 0,
        sink_modes: if pps { SINK_MODE_PPS } else { 0 } | if avs { SINK_MODE_AVS } else { 0 },
        spr_minimum_pdp: config.pdp.minimum,
        spr_operational_pdp: config.pdp.operational,
        spr_maximum_pdp: config.pdp.maximum,
        epr_minimum_pdp: 0,
        epr_operational_pdp: 0,
        epr_maximum_pdp: 0,
    }
}

/// The answer to a Get_Manufacturer_Info (Table 6.56) whose data block is
/// `request`: the config's VID, PID and manufacturer string for target 0
/// (Port/Cable Plug), the "Not Supported" answer (Table 6.57) for any other
/// target.
pub fn manufacturer_info(request: &[u8], config: &SinkConfig) -> ManufacturerInfo {
    answer::manufacturer_info(request, &config.identity, &config.manufacturer)
}

/// Decides the answer to a received Vendor_Defined message: Discover Identity
/// is answered as a PSD; every other structured request a NAK; unstructured
/// VDMs Not_Supported (PD 3.x).
pub fn vdm_action(request: &Message, config: &SinkConfig, revision: SpecRevision) -> VdmAction {
    answer::vdm_action(request, SENDER, revision, |version| {
        Message::discover_identity_ack_psd_unchecked(&config.identity, version, SENDER, revision)
    })
}
