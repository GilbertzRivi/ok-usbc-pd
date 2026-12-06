//! The sink's configuration (feature `sink`): its Sink_Capabilities PDOs, what
//! to ask for, the RDO flags, its identity and its PDP. `SinkConfig::validate`
//! checks it against PD 3.2 (6.4.1.1 PDO order, Table 6.14 PPS range, 6.1.5
//! VID and PID, Table 6.61 PDP) and builds its Sink_Capabilities message the
//! way the engine sends it; downstream builds the config, there is no
//! default.

use super::policy::Want;
use crate::answer::{IdentityError, validate_identity};
use crate::message::blocks::MAX_MANUFACTURER_STRING;
use crate::message::header::{Sender, SpecRevision};
use crate::message::pdo::SinkPdo;
use crate::message::vdm::Identity;
use crate::message::{MAX_OBJECTS, Message};
use crate::spec::{MAX_CURRENT, PPS_MAX_VOLTAGE, SPR_MAX_PDP, SPR_MAX_VOLTAGE, VSAFE_5V};
use crate::units::Millivolts;

/// The roles in the header of the sink's Sink_Capabilities: Sink and UFP.
const SENDER: Sender = Sender::SINK_UFP;
/// The revision the PDOs are checked at: the check of Sink_Capabilities is
/// the same at every revision.
const REVISION: SpecRevision = SpecRevision::V3;

/// Everything the sink engine needs from downstream. `validate` checks it,
/// and `Sink::new` refuses a config that fails.
///
/// # Examples
///
/// A sink of a vendor without a USB VID that takes 5 V or 9 V at up to 3 A
/// and asks for 9 V at 2 A. The values are an example, not a default.
///
/// ```
/// use ok_usbc_pd::heapless::Vec;
/// use ok_usbc_pd::message::pdo::{FastRoleSwap, FixedSink, SinkPdo};
/// use ok_usbc_pd::message::vdm::Identity;
/// use ok_usbc_pd::sink::{SinkConfig, SinkPdp, Want};
/// use ok_usbc_pd::units::{Milliamps, Millivolts};
///
/// // Only the 5 V PDO has Higher Capability: the sink needs more than 5 V.
/// let fixed = |voltage| {
///     SinkPdo::Fixed(FixedSink {
///         voltage: Millivolts(voltage),
///         max_current: Milliamps(3000),
///         dual_role_power: false,
///         higher_capability: voltage == 5000,
///         unconstrained_power: false,
///         usb_communications_capable: false,
///         dual_role_data: false,
///         fast_role_swap: FastRoleSwap::NotSupported,
///     })
/// };
/// let config = SinkConfig {
///     pdos: [fixed(5000), fixed(9000)].into_iter().collect(),
///     want: Want::Fixed {
///         voltage: Millivolts(9000),
///         current: Milliamps(2000),
///     },
///     usb_communications_capable: false,
///     no_usb_suspend: true,
///     identity: Identity {
///         vid: 0xFFFF,
///         pid: 0,
///         xid: 0,
///         bcd_device: 0x0100,
///     },
///     fw_version: 1,
///     hw_version: 1,
///     manufacturer: Vec::new(),
///     pdp: SinkPdp {
///         minimum: 5,
///         operational: 18,
///         maximum: 27,
///     },
/// };
/// assert!(config.validate().is_ok());
/// ```
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SinkConfig {
    /// Sink_Capabilities: the 5 V Fixed PDO first, which alone carries the
    /// device flags, then the other Fixed PDOs by rising voltage up to 20 V,
    /// then the rest (PPS from 5 V up to 21 V, AVS, Battery, Variable).
    /// Each current is 5 A at most.
    pub pdos: heapless::Vec<SinkPdo, MAX_OBJECTS>,
    /// What to ask for until downstream says otherwise (`SinkLink::want`).
    pub want: Want,
    /// The USB Communications Capable flag of the Request (Table 6.19).
    pub usb_communications_capable: bool,
    /// The No USB Suspend flag of the Request (Table 6.19).
    pub no_usb_suspend: bool,
    /// The sink's VID, PID and XID, in its Discover Identity answer and in
    /// Sink_Capabilities_Extended. A vendor without a USB-IF VID uses VID
    /// 0xFFFF and PID 0 (6.1.5).
    pub identity: Identity,
    /// Firmware Version of Sink_Capabilities_Extended, assigned by the vendor
    /// (Table 6.61 byte 8).
    pub fw_version: u8,
    /// Hardware Version of Sink_Capabilities_Extended, assigned by the vendor
    /// (Table 6.61 byte 9).
    pub hw_version: u8,
    /// The Manufacturer String the sink answers Get_Manufacturer_Info for the
    /// port with (Table 6.57): vendor defined, 0..21 characters.
    pub manufacturer: heapless::Vec<u8, MAX_MANUFACTURER_STRING>,
    /// The sink's PDP for Sink_Capabilities_Extended.
    pub pdp: SinkPdp,
}

impl SinkConfig {
    /// Checks the config against the spec.
    ///
    /// # Errors
    ///
    /// Returns `Err` with the first problem found: the PDOs in order, then
    /// the Sink_Capabilities message of all of them, then the PDP, then the
    /// identity.
    pub fn validate(&self) -> Result<(), SinkConfigError> {
        let Some(SinkPdo::Fixed(first)) = self.pdos.first() else {
            return Err(SinkConfigError::NoSafe5V);
        };
        if first.voltage != VSAFE_5V {
            return Err(SinkConfigError::NoSafe5V);
        }
        let mut last_fixed = Millivolts(0);
        // Fixed PDOs come first (6.4.1.2 via 6.4.1.1).
        let mut past_fixed = false;
        for pdo in &self.pdos {
            match pdo {
                SinkPdo::Fixed(fixed) => {
                    if past_fixed || fixed.voltage <= last_fixed {
                        return Err(SinkConfigError::PdoOrder);
                    }
                    if fixed.voltage > SPR_MAX_VOLTAGE {
                        return Err(SinkConfigError::FixedAboveSpr);
                    }
                    if fixed.max_current > MAX_CURRENT {
                        return Err(SinkConfigError::Current);
                    }
                    last_fixed = fixed.voltage;
                }
                SinkPdo::Pps(pps) => {
                    past_fixed = true;
                    if pps.min_voltage != VSAFE_5V
                        || pps.max_voltage <= pps.min_voltage
                        || pps.max_voltage > PPS_MAX_VOLTAGE
                    {
                        return Err(SinkConfigError::PpsRange);
                    }
                    if pps.max_current > MAX_CURRENT {
                        return Err(SinkConfigError::Current);
                    }
                }
                SinkPdo::Battery(_)
                | SinkPdo::Variable(_)
                | SinkPdo::SprAvs(_)
                | SinkPdo::EprAvs(_)
                | SinkPdo::Other(_) => past_fixed = true,
            }
        }
        if Message::sink_capabilities(&self.pdos, SENDER, REVISION).is_none() {
            return Err(SinkConfigError::Capabilities);
        }
        let pdp = &self.pdp;
        if !(pdp.minimum <= pdp.operational
            && pdp.operational <= pdp.maximum
            && pdp.maximum <= SPR_MAX_PDP)
        {
            return Err(SinkConfigError::Pdp);
        }
        validate_identity(&self.identity).map_err(|e| match e {
            IdentityError::Vid => SinkConfigError::Vid,
            IdentityError::PidWithoutVid => SinkConfigError::PidWithoutVid,
        })?;
        Ok(())
    }
}

/// What `SinkConfig::validate` found wrong with a config.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SinkConfigError {
    /// The first Sink PDO is not the 5 V Fixed one (6.4.1.1).
    NoSafe5V,
    /// The PDOs are out of order: the Fixed ones go by voltage, lowest
    /// first, then the APDOs (6.4.1.1).
    PdoOrder,
    /// A Fixed PDO is above 20 V, the highest of SPR (Table 3.1).
    FixedAboveSpr,
    /// A Fixed or PPS PDO is above 5 A.
    Current,
    /// A PPS APDO does not run from 5 V, the one Minimum Voltage Table 6.14
    /// allows (3.3 V is deprecated), up to at most 21 V.
    PpsRange,
    /// The Sink_Capabilities message of the PDOs is not valid, as
    /// `Message::is_valid` checks it: an Invalid APDO (Table 6.7), an EPR AVS
    /// APDO (6.4.1.1), device flags on a PDO other than the first, Battery,
    /// Variable or SPR AVS PDOs out of order, or a value too large for its
    /// field. The engine could not send it.
    Capabilities,
    /// The SPR PDP breaks minimum <= operational <= maximum <= 100 W.
    Pdp,
    /// The VID is 0, which names no vendor; one without a USB-IF VID uses
    /// 0xFFFF (6.1.5).
    Vid,
    /// The VID is 0xFFFF with a PID other than 0 (6.1.5).
    PidWithoutVid,
    /// The EPR PDOs (`SinkEpr::pdos`) are wrong: EPR Fixed ones by voltage,
    /// then at most one EPR AVS APDO (6.5.19, Tables 3.5, 4.4).
    EprPdos,
    /// The EPR PDP breaks 0 < operational and minimum <= operational <=
    /// maximum <= 240 W (Table 6.61).
    EprPdp,
}

/// The sink's power in W, for Sink_Capabilities_Extended (Table 6.61): what
/// it needs at least, what it runs on, what it can take.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SinkPdp {
    /// SPR Sink Minimum PDP in W (Table 6.61 byte 18, 6.5.16.1).
    pub minimum: u8,
    /// SPR Sink Operational PDP in W (Table 6.61 byte 19). 0..100 is valid.
    pub operational: u8,
    /// SPR Sink Maximum PDP in W (Table 6.61 byte 20). 0..100 is valid.
    pub maximum: u8,
}

error_texts!(SinkConfigError {
    SinkConfigError::NoSafe5V => "the first PDO is not the vSafe5V fixed one",
    SinkConfigError::PdoOrder => "the PDOs are out of order",
    SinkConfigError::FixedAboveSpr => "a fixed PDO is above 20 V",
    SinkConfigError::Current => "a PDO is above 5 A",
    SinkConfigError::PpsRange => "a PPS APDO does not run from 5 V up to at most 21 V",
    SinkConfigError::Capabilities => "the Sink_Capabilities of the PDOs are not valid",
    SinkConfigError::Pdp => "the SPR PDP is out of order or above 100 W",
    SinkConfigError::Vid => "the VID is 0",
    SinkConfigError::PidWithoutVid => "a PID without a VID",
    SinkConfigError::EprPdos => "the EPR PDOs are wrong",
    SinkConfigError::EprPdp => "the EPR PDP is out of order, 0 or above 240 W",
});
