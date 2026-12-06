//! The Extended Power Range of the source (3.2.5.3, 7.30), feature
//! `experimental-epr`: what an EPR source offers beyond 100 W and how an
//! EPR_Request is read against it. `Source::with_epr` hands a `SourceEpr`
//! to the engine, which then sets EPR Capable in its vSafe5V PDO and enters
//! EPR Mode when an EPR sink asks for it over an EPR cable (7.30.1).
//!
//! The capabilities follow Tables 3.5 and 3.6: EPR Fixed supplies of 28 V,
//! 36 V and 48 V as the Port Maximum PDP requires them, each at
//! min(5 A, PDP / voltage), and one EPR AVS APDO from 15 V to the highest of
//! them at the present PDP (6.5.18). In EPR_Source_Capabilities they come
//! from object position 8 on, after the SPR caps and their zero padding.
//!
//! Without the feature none of this, nor the engine's EPR states, is
//! compiled.

use heapless::Vec;

use super::config::{SourceConfig, SourceConfigError};
use super::policy::{SourceContract, contract_for, still_offered_pdo};
use crate::message::header::SpecRevision;
use crate::message::pdo::{EprAvs, FixedSupply, SourcePdo};
use crate::message::rdo::Request;
use crate::power::SupplyRange;
use crate::spec::{
    self, CURRENT_UNIT_10MA, EPR_AVS_MIN, EPR_FIXED_VOLTAGES, EPR_PDOS, MAX_CURRENT, MW_PER_W,
    PPS_MAX_VOLTAGE, SPR_AVS_TIER, SPR_MAX_VOLTAGE, VSAFE_5V,
};
use crate::units::{Milliamps, Millivolts, Milliwatts};

/// The Fixed supplies an EPR source has in SPR: exactly the required ones
/// of Table 3.1 at 100 W, since it "Shall Not implement optional Fixed
/// PDOs" (3.2.4 item 5).
const SPR_FIXED: [Millivolts; 4] = [VSAFE_5V, Millivolts(9000), SPR_AVS_TIER, SPR_MAX_VOLTAGE];
/// The PDP above which each EPR Fixed voltage of `EPR_FIXED_VOLTAGES` is
/// required, in W (Table 3.5): 28 V always, 36 V above 140 W, 48 V above
/// 180 W.
const EPR_FIXED_ABOVE_PDP: [u32; 3] = [0, 140, 180];

/// The EPR PDOs of EPR_Source_Capabilities, from object position 8 on
/// (6.5.18): the EPR Fixed supplies, then the EPR AVS APDO.
pub type EprCaps = Vec<SourcePdo, EPR_PDOS>;

/// The first object position of the EPR PDOs (6.5.18).
pub const FIRST_EPR_POSITION: u8 = spec::FIRST_EPR_POSITION;

/// The Extended Power Range of a source (3.2.5.3): the EPR Fixed supplies
/// it offers and its Port Maximum PDP. The EPR AVS APDO, 15 V up to the
/// highest of them, always comes with them (Table 3.6 note 3, 6.5.18).
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SourceEpr {
    /// The EPR Fixed supplies, lowest first: 28 V, 36 V, 48 V as Table 3.5
    /// requires them for `pdp`: 28 V always, 36 V above 140 W, 48 V above
    /// 180 W, and none that is not required.
    pub fixed: Vec<Millivolts, { EPR_FIXED_VOLTAGES.len() }>,
    /// Port Maximum PDP in W, over 100 and at most 240 (3.2.5.3).
    pub pdp: u32,
}

impl SourceEpr {
    /// Checks the EPR part against 3.2.5.3 and Table 3.5, and the SPR part
    /// of `config` against what an EPR source needs in SPR.
    ///
    /// # Errors
    ///
    /// Returns `Err` for the first check that fails: with `EprSpr` for SPR
    /// Fixed supplies other than 5, 9, 15 and 20 V, an SPR PDP other than
    /// 100 W or less than 5 A; with `EprPps` for a PPS APDO that is not the
    /// 20 V Prog one; with `EprPdp` for an EPR PDP outside 101..=240; with
    /// `EprFixed` for EPR Fixed supplies other than those Table 3.5
    /// requires.
    pub fn validate(&self, config: &SourceConfig) -> Result<(), SourceConfigError> {
        if config.fixed[..] != SPR_FIXED
            || config.pdp != u32::from(spec::SPR_MAX_PDP)
            || config.max_current != MAX_CURRENT
        {
            return Err(SourceConfigError::EprSpr);
        }
        // The 20 V Prog APDO (3.2.5.3 item 6).
        if config.pps.is_some_and(|pps| pps.max != PPS_MAX_VOLTAGE) {
            return Err(SourceConfigError::EprPps);
        }
        if !(u32::from(spec::SPR_MAX_PDP) + 1..=u32::from(spec::EPR_MAX_PDP)).contains(&self.pdp) {
            return Err(SourceConfigError::EprPdp);
        }
        let required = EPR_FIXED_ABOVE_PDP
            .iter()
            .zip(EPR_FIXED_VOLTAGES)
            .filter(|&(&above, _)| self.pdp > above)
            .map(|(_, voltage)| voltage);
        if !self.fixed.iter().copied().eq(required) {
            return Err(SourceConfigError::EprFixed);
        }
        Ok(())
    }

    /// Checks that every EPR voltage, 15 V for the AVS APDO and 5 A are
    /// within the converter's range.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SourceConfigError::BeyondSupply` if one is not.
    pub fn fits(&self, range: &SupplyRange) -> Result<(), SourceConfigError> {
        let within = |voltage: Millivolts| range.contains(voltage);
        if !within(EPR_AVS_MIN)
            || !self.fixed.iter().all(|&voltage| within(voltage))
            || range.max_current < MAX_CURRENT
        {
            return Err(SourceConfigError::BeyondSupply);
        }
        Ok(())
    }
}

/// The EPR PDP the EPR caps offer at `current`, the offered current: the
/// configured one at 5 A, else at most what 28 V carries at `current`, so
/// that min(5 A, PDP / voltage) of every EPR PDO stays within it (Table
/// 3.6).
pub fn present_pdp(epr: &SourceEpr, current: Milliamps) -> u32 {
    if current >= MAX_CURRENT {
        epr.pdp
    } else {
        // Below 5 A the lowest EPR Fixed voltage holds the PDP, so every EPR
        // PDO offers min(5 A, PDP / voltage) within the offered current.
        epr.pdp
            .min(spec::power_of(EPR_FIXED_VOLTAGES[0].0, current.0) / MW_PER_W)
    }
}

/// The EPR PDOs of EPR_Source_Capabilities at `current`, the offered
/// current (6.5.18, Table 3.6): each EPR Fixed supply at min(5 A, PDP /
/// voltage), rounded down to 10 mA, then the EPR AVS APDO from 15 V to the
/// highest of them at the present PDP.
pub fn caps(epr: &SourceEpr, current: Milliamps) -> EprCaps {
    let mut caps = EprCaps::new();
    let pdp = present_pdp(epr, current);
    for &voltage in &epr.fixed {
        let by_pdp =
            spec::current_at(pdp * MW_PER_W, voltage.0) / CURRENT_UNIT_10MA * CURRENT_UNIT_10MA;
        let _ = caps.push(SourcePdo::Fixed(FixedSupply {
            voltage,
            max_current: Milliamps(by_pdp.min(MAX_CURRENT.0).min(current.0)),
            dual_role_power: false,
            usb_suspend_supported: false,
            unconstrained_power: false,
            usb_communications_capable: false,
            dual_role_data: false,
            unchunked_extended_messages: false,
            epr_capable: false,
            peak_current: 0,
        }));
    }
    if let Some(&max_voltage) = epr.fixed.last() {
        let _ = caps.push(SourcePdo::EprAvs(EprAvs {
            min_voltage: EPR_AVS_MIN,
            max_voltage,
            pdp: Milliwatts(pdp * MW_PER_W),
            peak_current: 0,
        }));
    }
    caps
}

/// The PDO at an Object Position: 1 to 7 in the SPR caps, from 8 on in the EPR
/// ones (6.5.18). Returns `None` for 0, an unused position or one past the end.
pub fn pdo_at<'c>(
    spr: &'c [SourcePdo],
    epr: &'c [SourcePdo],
    position: u8,
) -> Option<&'c SourcePdo> {
    match position {
        0 => None,
        1..FIRST_EPR_POSITION => spr.get(usize::from(position) - 1),
        _ => epr.get(usize::from(position - FIRST_EPR_POSITION)),
    }
}

/// Reads an EPR_Request in EPR Mode as `policy::contract` reads a Request:
/// against the PDO at its position in the SPR caps or, from position 8, in
/// the EPR PDOs. An EPR Fixed PDO is read as a Fixed one, the EPR AVS APDO
/// takes 15 V up to its maximum in 100 mV steps at no more than min(5 A,
/// PDP / voltage) (3.2.5.3 item 7, 4.1.3.2.4), rounded down to the 50 mA of
/// the RDO (Table 6.22, `EprAvs::current_at`). The contract's `epr` is set.
/// Returns `None` where `policy::contract` would, and for a position without
/// a PDO.
pub fn contract(
    request: &Request,
    caps: &[SourcePdo],
    epr: &[SourcePdo],
    revision: SpecRevision,
) -> Option<SourceContract> {
    let pdo = pdo_at(caps, epr, request.position())?;
    contract_for(request, pdo, true, revision)
}

/// Whether the contract still stands against the caps in EPR Mode, as
/// `policy::still_offered` decides it: the SPR PDOs and the EPR ones from
/// position 8.
pub fn still_offered(contract: &SourceContract, caps: &[SourcePdo], epr: &[SourcePdo]) -> bool {
    pdo_at(caps, epr, contract.position).is_some_and(|pdo| still_offered_pdo(contract, pdo))
}
