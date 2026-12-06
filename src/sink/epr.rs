//! The Extended Power Range of the sink (7.30), feature `experimental-epr`:
//! what an EPR sink takes beyond 100 W and says about itself.
//! `Sink::with_epr` hands a `SinkEpr` to the engine, which then sets EPR
//! Capable in its RDOs (6.4.2.1.10) and, in an SPR contract with a source
//! whose vSafe5V PDO carries EPR Capable, enters EPR Mode by itself
//! (7.30.1). In EPR Mode the `Want` picks from the EPR caps too.
//!
//! Without the feature none of this, nor the engine's EPR states, is
//! compiled.

use heapless::Vec;

use super::config::{SinkConfig, SinkConfigError, SinkPdp};
use super::policy::{Choice, SourceCaps, Want, choose_in};
use crate::message::blocks::{
    EprCapabilitiesBytes, MAX_SPR_PDOS, epr_capabilities, epr_source_pdos,
};
use crate::message::pdo::{SinkPdo, SourcePdo};
use crate::spec::{
    EPR_AVS_MIN, EPR_FIXED_VOLTAGES, EPR_MAX_PDP, EPR_MAX_VOLTAGE, EPR_PDOS, MAX_CURRENT,
    SPR_MAX_VOLTAGE,
};

/// The EPR PDOs of EPR_Source_Capabilities, from object position 8 on
/// (6.5.18).
pub type EprCaps = Vec<SourcePdo, EPR_PDOS>;

/// What an EPR sink takes beyond SPR and its EPR PDP.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SinkEpr {
    /// The EPR PDOs of EPR_Sink_Capabilities, from object position 8
    /// (6.5.19): EPR Fixed ones (28, 36, 48 V) by voltage, then at most one
    /// EPR AVS APDO (15 V to at most 48 V).
    pub pdos: Vec<SinkPdo, EPR_PDOS>,
    /// EPR Sink Minimum, Operational and Maximum PDP of
    /// Sink_Capabilities_Extended (Table 6.61 bytes 21..23), up to 240 W.
    /// The Operational one goes into EPR_Mode (Enter) (7.30.1 step 1).
    pub pdp: SinkPdp,
}

impl SinkEpr {
    /// Checks the EPR PDOs against 6.5.19 and Tables 3.5 and 4.4, and the
    /// EPR PDP.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SinkConfigError::EprPdos` for no PDO, a Fixed PDO
    /// that is no EPR voltage or out of order, more than 5 A, an EPR AVS APDO
    /// out of 15 V to 48 V, with a minimum not below its maximum, not last or
    /// not the only one, or any other PDO type; and `EprPdp`
    /// unless 0 < operational and minimum <= operational <= maximum <= 240 W.
    pub fn validate(&self) -> Result<(), SinkConfigError> {
        if self.pdos.is_empty() {
            return Err(SinkConfigError::EprPdos);
        }
        let mut last_fixed = 0;
        let mut avs_seen = false;
        for pdo in &self.pdos {
            let valid = match pdo {
                SinkPdo::Fixed(fixed) => {
                    let ok = !avs_seen
                        && EPR_FIXED_VOLTAGES.contains(&fixed.voltage)
                        && fixed.voltage.0 > last_fixed
                        && fixed.max_current <= MAX_CURRENT;
                    last_fixed = fixed.voltage.0;
                    ok
                }
                SinkPdo::EprAvs(avs) => {
                    let ok = !avs_seen
                        && avs.min_voltage >= EPR_AVS_MIN
                        && avs.max_voltage <= EPR_MAX_VOLTAGE
                        && avs.min_voltage < avs.max_voltage;
                    avs_seen = true;
                    ok
                }
                _ => false,
            };
            if !valid {
                return Err(SinkConfigError::EprPdos);
            }
        }
        let pdp = &self.pdp;
        if !(pdp.operational > 0
            && pdp.minimum <= pdp.operational
            && pdp.operational <= pdp.maximum
            && pdp.maximum <= EPR_MAX_PDP)
        {
            return Err(SinkConfigError::EprPdp);
        }
        Ok(())
    }
}

/// Picks the Request in EPR Mode as `policy::choose` does in SPR: over the SPR
/// caps and the EPR PDOs from position 8, with EPR Capable in the RDO. Returns
/// `None` if the SPR caps have no vSafe5V Fixed PDO.
pub fn choose(
    caps: &[SourcePdo],
    epr: &[SourcePdo],
    want: &Want,
    config: &SinkConfig,
) -> Option<Choice> {
    choose_in(caps, epr, want, config, true)
}

/// Whether `pdo` is an EPR PDO: a Fixed one above 20 V, or the EPR AVS APDO.
fn is_epr_pdo(pdo: &SourcePdo) -> bool {
    match pdo {
        SourcePdo::Fixed(fixed) => fixed.voltage > SPR_MAX_VOLTAGE,
        SourcePdo::EprAvs(_) => true,
        _ => false,
    }
}

/// The SPR caps (positions 1 to 7, up to the zero padding) and the EPR PDOs
/// (from position 8) of an EPR_Source_Capabilities data block (6.5.18). Returns
/// `None` if an EPR PDO sits in positions 1 to 7, which in EPR Mode is a Hard
/// Reset (7.30.7.3).
pub fn source_caps(data: &[u8]) -> Option<(SourceCaps, EprCaps)> {
    let pdos = epr_source_pdos(data);
    let spr: SourceCaps = pdos
        .iter()
        .take(MAX_SPR_PDOS)
        .map_while(|pdo| *pdo)
        .collect();
    if pdos.iter().take(MAX_SPR_PDOS).flatten().any(is_epr_pdo) {
        return None;
    }
    let epr: EprCaps = pdos
        .iter()
        .skip(MAX_SPR_PDOS)
        .map_while(|pdo| *pdo)
        .collect();
    Some((spr, epr))
}

/// The EPR_Sink_Capabilities data block (6.5.19): the SPR PDOs of the
/// config, zeros to position 7, the EPR ones.
pub fn sink_capabilities(config: &SinkConfig, epr: &SinkEpr) -> EprCapabilitiesBytes {
    let spr: Vec<u32, MAX_SPR_PDOS> = config.pdos.iter().map(|pdo| pdo.bits()).collect();
    let epr: Vec<u32, EPR_PDOS> = epr.pdos.iter().map(|pdo| pdo.bits()).collect();
    epr_capabilities(&spr, &epr)
}
