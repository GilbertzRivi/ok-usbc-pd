//! The supervisor's configuration and the checks that only need the config:
//! `PowerConfig` (what the converter can do, the limits and margins the
//! supervisor checks against, the latch, the thermal limits), its
//! `validate`, and the pure checks `settled`, `over_limit`, `fixed_limit`
//! and `in_current_limit`. The board builds the config; `validate` rejects
//! values the supervisor cannot work with (for example a converter that
//! cannot put out vSafe5V). Part of feature `source`.

use crate::spec::VSAFE_5V;
use crate::units::{DeciCelsius, Milliamps, Millivolts};

/// The current, in percent of the limit, from which the converter counts as
/// held in its current limit (`PowerConfig::in_current_limit`).
const LIMITED_CURRENT_PERCENT: u32 = 95;
/// The current, in percent of the limit, under which a converter already in
/// the limit counts as out of it: a PPS sink hovers at its limit, and every
/// change of the flag sends it an Alert.
const UNLIMITED_CURRENT_PERCENT: u32 = 90;
/// How far the output has to be under the target for the limit, in percent of
/// the target (2 %, or `LIMITED_DROP_MIN_MV` if that is more). Once in the
/// limit, half of it.
const LIMITED_DROP_PERCENT: u32 = 2;
/// The least drop of the output under the target that counts for the limit,
/// in mV.
const LIMITED_DROP_MIN_MV: u32 = 100;
/// The lowest current limit a PPS source programs: iPpsCLMin, 1 A (4.1.3.2.2).
pub(crate) const PPS_MIN_LIMIT: Milliamps = Milliamps(1000);

/// What the converter can do and the limits the supervisor checks against.
/// `validate` checks it.
///
/// # Examples
///
/// A converter that puts out 3.3 V to 21 V at up to 3 A and waits at 5 V.
/// The values are an example, not a default.
///
/// ```
/// use ok_usbc_pd::power::{PowerConfig, ThermalConfig, Tolerance};
/// use ok_usbc_pd::units::{DeciCelsius, Milliamps, Millivolts};
///
/// const POWER: PowerConfig = PowerConfig {
///     min_voltage: Millivolts(3300),
///     max_voltage: Millivolts(21000),
///     max_current: Milliamps(3000),
///     idle_voltage: Millivolts(5000),
///     idle_current: Milliamps(1000),
///     settle_tolerance: Tolerance {
///         percent: 5,
///         plus: 200,
///     },
///     overvoltage_margin: Tolerance {
///         percent: 10,
///         plus: 300,
///     },
///     current_margin: Tolerance {
///         percent: 10,
///         plus: 100,
///     },
///     faults_until_latch: 3,
///     thermal: ThermalConfig {
///         warning: DeciCelsius(700),
///         warning_clear: DeciCelsius(650),
///         overheat: DeciCelsius(900),
///         cooled: DeciCelsius(800),
///         derated_current: Milliamps(2000),
///     },
/// };
/// assert!(POWER.validate().is_ok());
/// ```
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PowerConfig {
    /// The lowest voltage the converter can put out. A Set below it is
    /// refused, and Off programs it while it discharges. It has to be below
    /// `max_voltage`.
    pub min_voltage: Millivolts,
    /// The highest voltage the converter can put out. A Set above it is
    /// refused.
    pub max_voltage: Millivolts,
    /// The highest current limit the supervisor programs, and the most
    /// current the caps may offer when not derated (`Telemetry`'s
    /// `allowed_current`). At least 1 A.
    pub max_current: Milliamps,
    /// The voltage the converter waits at with the switch open, so an attach
    /// only closes the switch. It has to be within
    /// `min_voltage..=max_voltage`.
    pub idle_voltage: Millivolts,
    /// The current limit of the converter at idle. At most `max_current`.
    pub idle_current: Milliamps,
    /// How close the output has to come to the target (in mV).
    ///
    /// A reading is settled when it differs from the target by at most
    /// `percent` of the target plus `plus` (`settled`).
    pub settle_tolerance: Tolerance,
    /// How far above the target the output may go before it is a fault (mV).
    ///
    /// The limit is the target plus `percent` of the target plus `plus`
    /// (`over_limit`).
    pub overvoltage_margin: Tolerance,
    /// The limit above a fixed contract's current, so a sink drawing all of it
    /// does not run the converter into its limit (mA).
    ///
    /// The limit is the current plus `percent` of the current plus `plus`,
    /// at most `max_current` (`fixed_limit`).
    pub current_margin: Tolerance,
    /// Faults in a row that latch the switch open until downstream clears it.
    ///
    /// Faults of kind Overtemperature are not counted, and the count starts
    /// over after 30 s in Ready. Not 0.
    pub faults_until_latch: u32,
    /// The thermal limits.
    pub thermal: ThermalConfig,
}

impl PowerConfig {
    /// Checks the config.
    ///
    /// # Errors
    ///
    /// Returns `Err` with the first problem found, never
    /// `PowerConfigError::TooManyWatched`: that one comes from
    /// `Supervisor::new`, which calls this first.
    pub fn validate(&self) -> Result<(), PowerConfigError> {
        if self.min_voltage >= self.max_voltage {
            return Err(PowerConfigError::VoltageRange);
        }
        if !(self.min_voltage..=self.max_voltage).contains(&VSAFE_5V) {
            return Err(PowerConfigError::NoSafe5V);
        }
        if !(self.min_voltage..=self.max_voltage).contains(&self.idle_voltage) {
            return Err(PowerConfigError::IdleVoltage);
        }
        if self.idle_current > self.max_current {
            return Err(PowerConfigError::IdleCurrent);
        }
        if self.max_current < PPS_MIN_LIMIT {
            return Err(PowerConfigError::MaxCurrentBelowPpsMinimum);
        }
        let tolerances = [
            self.settle_tolerance,
            self.overvoltage_margin,
            self.current_margin,
        ];
        if tolerances.iter().any(|tolerance| tolerance.percent > 100) {
            return Err(PowerConfigError::Tolerance);
        }
        if self.faults_until_latch == 0 {
            return Err(PowerConfigError::ZeroFaultsUntilLatch);
        }
        let t = &self.thermal;
        if !(t.warning_clear < t.warning && t.warning <= t.cooled && t.cooled < t.overheat) {
            return Err(PowerConfigError::ThermalOrder);
        }
        if t.derated_current > self.max_current {
            return Err(PowerConfigError::DeratedCurrent);
        }
        Ok(())
    }

    /// Whether `reading` is within the settle tolerance of `target`: the
    /// difference is at most `settle_tolerance` applied to `target`.
    pub fn settled(&self, reading: Millivolts, target: Millivolts) -> bool {
        reading.0.abs_diff(target.0) <= self.settle_tolerance.of(target.0)
    }

    /// Whether `reading` is above `target` by more than the overvoltage
    /// margin applied to `target`.
    pub fn over_limit(&self, reading: Millivolts, target: Millivolts) -> bool {
        reading.0 > target.0 + self.overvoltage_margin.of(target.0)
    }

    /// The current limit for a fixed contract of `current`: the current plus
    /// `current_margin`, at most `max_current`.
    pub fn fixed_limit(&self, current: Milliamps) -> Milliamps {
        Milliamps((current.0 + self.current_margin.of(current.0)).min(self.max_current.0))
    }

    /// Whether the converter is held in its current limit: the current at 95 %
    /// of the limit or more and the output under the target by 2 % or 100 mV;
    /// once in (`limited`), until the current falls under 90 % or the output
    /// comes within half of that drop. A settle tolerance such as 5 % + 200 mV
    /// misses a phone pulling the limit at 10.06 V with the output 370 mV
    /// under; the current alone flags one drawing 97 % of its own request with
    /// the output on its target.
    pub fn in_current_limit(
        &self,
        current: Milliamps,
        limit: Milliamps,
        output: Millivolts,
        target: Millivolts,
        limited: bool,
    ) -> bool {
        let drop = (target.0 * LIMITED_DROP_PERCENT / 100).max(LIMITED_DROP_MIN_MV);
        let (percent, drop) = if limited {
            (UNLIMITED_CURRENT_PERCENT, drop / 2)
        } else {
            (LIMITED_CURRENT_PERCENT, drop)
        };
        current.0 * 100 >= limit.0 * percent && output.0 + drop < target.0
    }
}

/// Why a `PowerConfig` was rejected, by `PowerConfig::validate` or by
/// `Supervisor::new`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum PowerConfigError {
    /// `min_voltage` is not below `max_voltage`.
    VoltageRange,
    /// vSafe5V (5 V) is outside the converter's range.
    NoSafe5V,
    /// `idle_voltage` is outside `min_voltage..=max_voltage`.
    IdleVoltage,
    /// `idle_current` is above `max_current`.
    IdleCurrent,
    /// `max_current` is below 1 A: a PPS source limits down to 1 A
    /// (iPpsCLMin).
    MaxCurrentBelowPpsMinimum,
    /// `faults_until_latch` is 0.
    ZeroFaultsUntilLatch,
    /// The thermal temperatures are not in the order `warning_clear` <
    /// `warning` <= `cooled` < `overheat`.
    ThermalOrder,
    /// `thermal.derated_current` is above `max_current`.
    DeratedCurrent,
    /// A tolerance's `percent` is over 100.
    Tolerance,
    /// More heartbeats than the supervisor watches (4).
    TooManyWatched,
}

/// The thermal limits of the converter: from `warning` the caps offer at most
/// `derated_current`, back to full below `warning_clear`; from `overheat`
/// the switch opens and stays open until `cooled` (then still derated).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ThermalConfig {
    /// From this temperature on the state is Warning (`ThermalState`).
    pub warning: DeciCelsius,
    /// Once in Warning or Overheated, the state stays Warning down to this
    /// temperature; below it the state is Normal.
    pub warning_clear: DeciCelsius,
    /// From this temperature on the state is Overheated: the switch opens.
    pub overheat: DeciCelsius,
    /// Once Overheated, the state stays Overheated until the temperature is
    /// below this, then it is Warning (or Normal below `warning_clear`).
    pub cooled: DeciCelsius,
    /// The most current the caps may offer in Warning and Overheated.
    pub derated_current: Milliamps,
}

/// A margin of a percentage of the value plus a fixed part.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Tolerance {
    /// The percentage of the value. `PowerConfig::validate` rejects more than
    /// 100.
    pub percent: u32,
    /// The fixed part, in the unit of the value the margin is applied to (mV
    /// or mA, as the field using the tolerance says).
    pub plus: u32,
}

impl Tolerance {
    /// The margin for `value`: `percent` of it plus `plus`.
    pub(crate) const fn of(self, value: u32) -> u32 {
        value * self.percent / 100 + self.plus
    }
}

error_texts!(PowerConfigError {
    PowerConfigError::VoltageRange => "the minimum voltage is not below the maximum",
    PowerConfigError::NoSafe5V => "vSafe5V is outside the converter's range",
    PowerConfigError::IdleVoltage => "the idle voltage is outside the range",
    PowerConfigError::IdleCurrent => "the idle current is above the maximum",
    PowerConfigError::MaxCurrentBelowPpsMinimum => "the maximum current is below 1 A",
    PowerConfigError::ZeroFaultsUntilLatch => "the faults until the latch are zero",
    PowerConfigError::ThermalOrder => "the thermal temperatures are out of order",
    PowerConfigError::DeratedCurrent => "the derated current is above the maximum",
    PowerConfigError::Tolerance => "a tolerance is over 100 %",
    PowerConfigError::TooManyWatched => "more than 4 watched heartbeats",
});
