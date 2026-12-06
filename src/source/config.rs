//! The source's configuration, and its check against the spec and against
//! the supervisor's converter. Core holds no board values: downstream builds
//! a `SourceConfig` and `SourceConfig::validate` says whether it can be
//! offered as Source_Capabilities (6.4.1.1, 6.4.1.3) and answered in
//! Source_Capabilities_Extended (Table 6.50), Manufacturer_Info (Table 6.57)
//! and Discover Identity.
//!
//! Gated by the `source` feature.

use embassy_time::Duration;

use crate::answer::{IdentityError, validate_identity};
use crate::message::MAX_OBJECTS;
use crate::message::blocks::MAX_MANUFACTURER_STRING;
use crate::message::vdm::Identity;
use crate::power::SupplyRange;
use crate::spec::{self, DEFAULT_CURRENT, MAX_CURRENT, SPR_AVS_TIER, SPR_MAX_VOLTAGE, VSAFE_5V};
use crate::units::{Milliamps, Millivolts};

/// The longest first-caps delay `validate` accepts: tFirstSourceCap, the first
/// Source_Capabilities within 250 ms of vSafe5V (7.31.3.3).
const FIRST_CAPS_DELAY_MAX: Duration = Duration::from_millis(250);
/// The maximum voltages of the PPS APDOs in SPR, in mV: 9 V Prog, 15 V Prog
/// and 20 V Prog (Table 4.2).
const PPS_MAX_VOLTAGES: [u32; 3] = [11000, 16000, 21000];

/// What the source offers and says about itself. Check it with
/// `SourceConfig::validate`, and with `SourceConfig::fits` against the
/// converter, before the engine takes it.
///
/// # Examples
///
/// A 27 W charger of a vendor without a USB VID: Fixed 5 V and 9 V at 3 A.
/// The values are an example, not a default.
///
/// ```
/// use embassy_time::Duration;
/// use ok_usbc_pd::heapless::Vec;
/// use ok_usbc_pd::message::vdm::Identity;
/// use ok_usbc_pd::source::{Queries, SourceConfig};
/// use ok_usbc_pd::units::{Milliamps, Millivolts};
///
/// let config = SourceConfig {
///     fixed: [5000, 9000].into_iter().map(Millivolts).collect(),
///     max_current: Milliamps(3000),
///     avs: false,
///     pps: None,
///     unconstrained_power: true,
///     pdp: 27,
///     identity: Identity {
///         vid: 0xFFFF,
///         pid: 0,
///         xid: 0,
///         bcd_device: 0x0100,
///     },
///     fw_version: 1,
///     hw_version: 1,
///     manufacturer: Vec::new(),
///     first_caps_delay: Duration::from_millis(150),
///     queries: Queries::ALL,
/// };
/// assert!(config.validate().is_ok());
/// ```
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SourceConfig {
    /// Fixed supplies, from vSafe5V up, lowest first.
    pub fixed: heapless::Vec<Millivolts, MAX_OBJECTS>,
    /// The most the converter gives at any voltage; the caps offer this or
    /// what the cable and the derating allow, whichever is lower.
    pub max_current: Milliamps,
    /// The SPR AVS APDO, PD 3.x only: 9-15 V, and up to 20 V with a 20 V
    /// fixed supply. Needs a 15 V fixed supply (Table 6.15).
    pub avs: bool,
    /// The PPS APDO, PD 3.x only.
    pub pps: Option<PpsRange>,
    /// Unconstrained Power in the vSafe5V PDO (Table 6.8) and in the Source
    /// Inputs of Source_Capabilities_Extended (Table 6.50): the external
    /// supply powers the source while it charges, or charging is what it
    /// is for (a charger); `false` for a constrained one.
    pub unconstrained_power: bool,
    /// The Port Maximum PDP (6.4.10), in W: at most 100 in SPR.
    pub pdp: u32,
    /// The answer to Discover Identity; its VID, PID and XID also go into
    /// Source_Capabilities_Extended (Table 6.50) and its VID and PID into
    /// Manufacturer_Info (Table 6.57).
    ///
    /// A vendor without a USB-IF VID uses VID 0xFFFF and PID 0 (6.1.5).
    pub identity: Identity,
    /// The FW Version of Source_Capabilities_Extended (Table 6.50, byte 8).
    pub fw_version: u8,
    /// The HW Version of Source_Capabilities_Extended (Table 6.50, byte 9).
    pub hw_version: u8,
    /// The Manufacturer String of Manufacturer_Info (Table 6.57), answered
    /// when the sink asks for target 0 (the port).
    pub manufacturer: heapless::Vec<u8, MAX_MANUFACTURER_STRING>,
    /// From vSafe5V to the first Source_Capabilities. A sink controller
    /// powered from VBUS can still be starting up 2 ms after vSafe5V;
    /// chargers wait 100-200 ms.
    pub first_caps_delay: Duration,
    /// Which questions the engine asks a PD 3.x sink after the first
    /// contract.
    pub queries: Queries,
}

impl SourceConfig {
    /// Checks that the config is within the converter's range: every fixed
    /// supply, the PPS range, the top of the AVS range (20 V next to a 20 V
    /// fixed supply, else 15 V, which is a fixed supply too, see `validate`)
    /// and the maximum current.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SourceConfigError::BeyondSupply` if one is not.
    pub fn fits(&self, range: &SupplyRange) -> Result<(), SourceConfigError> {
        let within = |voltage: Millivolts| range.contains(voltage);
        let pps = self
            .pps
            .is_none_or(|pps| within(pps.min) && within(pps.max));
        // The SPR AVS APDO reaches 20 V only next to a 20 V fixed supply.
        let avs_top = if self.fixed.contains(&SPR_MAX_VOLTAGE) {
            SPR_MAX_VOLTAGE
        } else {
            SPR_AVS_TIER
        };
        let avs = !self.avs || within(avs_top);
        if !self.fixed.iter().all(|&voltage| within(voltage))
            || !pps
            || !avs
            || self.max_current > range.max_current
        {
            return Err(SourceConfigError::BeyondSupply);
        }
        Ok(())
    }

    /// Checks the config against the spec. A config that passes still has to
    /// `fits` the converter.
    ///
    /// # Errors
    ///
    /// Returns `Err` for the first check that fails.
    pub fn validate(&self) -> Result<(), SourceConfigError> {
        if self.fixed.first() != Some(&VSAFE_5V) {
            return Err(SourceConfigError::NoSafe5V);
        }
        if !self.fixed.windows(2).all(|pair| pair[0] < pair[1]) {
            return Err(SourceConfigError::FixedOrder);
        }
        if self.fixed.iter().any(|&voltage| voltage > SPR_MAX_VOLTAGE) {
            return Err(SourceConfigError::FixedAboveSpr);
        }
        if self.fixed.len() + usize::from(self.avs) + usize::from(self.pps.is_some()) > MAX_OBJECTS
        {
            return Err(SourceConfigError::TooManyPdos);
        }
        // The port's Rp offers 3 A at vSafe5V (USB Type-C), so the 5 V PDO
        // carries at least that.
        if self.max_current > MAX_CURRENT || self.max_current < DEFAULT_CURRENT {
            return Err(SourceConfigError::MaxCurrent);
        }
        if let Some(pps) = self.pps
            && !(pps.min == VSAFE_5V && PPS_MAX_VOLTAGES.contains(&pps.max.0))
        {
            return Err(SourceConfigError::PpsRange);
        }
        if self.first_caps_delay > FIRST_CAPS_DELAY_MAX {
            return Err(SourceConfigError::FirstCapsDelay);
        }
        // The caps offer no more than the PDP: the current of a Fixed PDO is
        // the PDP over its voltage (3.2.1 item 1).
        let highest = self.fixed.last().map_or(0, |voltage| voltage.0);
        if !(1..=u32::from(spec::SPR_MAX_PDP)).contains(&self.pdp)
            || spec::power_of(highest, self.max_current.0) > self.pdp * spec::MW_PER_W
        {
            return Err(SourceConfigError::Pdp);
        }
        if self.avs && !self.fixed.contains(&SPR_AVS_TIER) {
            return Err(SourceConfigError::AvsWithout15V);
        }
        validate_identity(&self.identity).map_err(|e| match e {
            IdentityError::Vid => SourceConfigError::Vid,
            IdentityError::PidWithoutVid => SourceConfigError::PidWithoutVid,
        })?;
        Ok(())
    }
}

/// Why a `SourceConfig` was refused.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SourceConfigError {
    /// The first fixed supply is not 5 V, vSafe5V (6.4.1.1).
    NoSafe5V,
    /// The fixed supplies are not in voltage order, lowest first (6.4.1.1).
    FixedOrder,
    /// A fixed supply is above 20 V, the highest of SPR (Table 3.1).
    FixedAboveSpr,
    /// The fixed supplies and APDOs are more than the 7 PDOs of
    /// Source_Capabilities (6.4.1.1).
    TooManyPdos,
    /// The maximum current is above 5 A, or below the 3 A that the port's
    /// Rp offers at vSafe5V.
    MaxCurrent,
    /// The PPS APDO does not go from 5 V to 11, 16 or 21 V (Tables 4.2 and
    /// 6.13; 3.3 V is deprecated).
    PpsRange,
    /// The delay to the first Source_Capabilities is over tFirstSourceCap
    /// (250 ms, 7.31.3.3).
    FirstCapsDelay,
    /// The PDP is 0 or above the 100 W of SPR, or the highest fixed supply at
    /// the maximum current is above it (3.2.1 item 1).
    Pdp,
    /// The SPR AVS APDO is on without a 15 V fixed supply, whose current its
    /// first tier carries (Table 6.15).
    AvsWithout15V,
    /// A voltage or the current beyond what the supervisor's converter can
    /// do.
    BeyondSupply,
    /// The VID is 0, which names no vendor; one without a USB-IF VID uses
    /// 0xFFFF (6.1.5).
    Vid,
    /// The VID is 0xFFFF but the PID is not 0, which goes with it (6.1.5).
    PidWithoutVid,
    /// The SPR part of an EPR source is not exactly the 5, 9, 15 and 20 V
    /// Fixed supplies (3.2.4 item 5, Table 3.1) with 100 W of SPR PDP and 5 A
    /// (3.2.5.3 item 4).
    EprSpr,
    /// The PPS APDO of an EPR source is not the 20 V Prog one, 5 V to 21 V
    /// (3.2.5.3 item 6).
    EprPps,
    /// The EPR PDP is not over 100 W and at most 240 W (3.2.5.3).
    EprPdp,
    /// The EPR Fixed supplies are not those Table 3.5 requires for the EPR
    /// PDP, lowest first.
    EprFixed,
}

/// The voltage range of the PPS APDO.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PpsRange {
    /// The APDO's minimum voltage; 5 V is the only value that validates.
    pub min: Millivolts,
    /// The APDO's maximum voltage: 11 V, 16 V or 21 V validate.
    pub max: Millivolts,
}

/// Questions to a PD 3.x sink after the first contract.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Queries {
    /// Asks Discover Identity.
    pub identity: bool,
    /// Asks Get_Manufacturer_Info.
    pub manufacturer: bool,
    /// Asks Get_Sink_Cap.
    pub sink_capabilities: bool,
    /// Asks Get_Sink_Cap_Extended.
    pub sink_capabilities_extended: bool,
    /// Asks Get_Battery_Cap, and Get_Battery_Status when the sink reports a
    /// battery; Battery_Status is then asked again every 10 s.
    pub battery: bool,
    /// Asks Get_Status.
    pub status: bool,
    /// Asks Get_Status of an active cable's plugs on SOP' and, with a SOP''
    /// controller, SOP'' (6.5.3, Table 6.52), again every 10 s: a plug in
    /// Thermal Shutdown or at its Maximum Operating Temperature limits the
    /// caps to 3 A.
    pub cable_status: bool,
}

impl Queries {
    /// Every question on.
    pub const ALL: Queries = Queries {
        identity: true,
        manufacturer: true,
        sink_capabilities: true,
        sink_capabilities_extended: true,
        battery: true,
        status: true,
        cable_status: true,
    };
}

error_texts!(SourceConfigError {
    SourceConfigError::NoSafe5V => "the first fixed supply is not vSafe5V",
    SourceConfigError::FixedOrder => "the fixed supplies are not in voltage order",
    SourceConfigError::FixedAboveSpr => "a fixed supply is above 20 V",
    SourceConfigError::TooManyPdos => "more than 7 PDOs",
    SourceConfigError::MaxCurrent => "the maximum current is above 5 A or below 3 A",
    SourceConfigError::PpsRange => "the PPS APDO does not go from 5 V to 11, 16 or 21 V",
    SourceConfigError::FirstCapsDelay => "the first caps delay is over tFirstSourceCap",
    SourceConfigError::Pdp => "the PDP is 0, above 100 W or below the highest fixed supply",
    SourceConfigError::AvsWithout15V => "the SPR AVS APDO has no 15 V fixed supply",
    SourceConfigError::BeyondSupply => "beyond what the converter can do",
    SourceConfigError::Vid => "the VID is 0",
    SourceConfigError::PidWithoutVid => "a PID without a VID",
    SourceConfigError::EprSpr => "the SPR part of an EPR source is not 5, 9, 15 and 20 V at 5 A",
    SourceConfigError::EprPps => "the PPS APDO of an EPR source is not 5 V to 21 V",
    SourceConfigError::EprPdp => "the EPR PDP is not over 100 W and at most 240 W",
    SourceConfigError::EprFixed => "the EPR fixed supplies do not match the EPR PDP",
});
