//! What a port is configured with: the CC thresholds that sort a reading
//! (`CcThresholds`, and for a sink `RpThresholds` and `VbusThresholds`) and the
//! timing of attach and detach, with a `validate` that checks the values.
//! They come from the board; the crate has no defaults. The thresholds and
//! tCCDebounce are USB Type-C's, not PD's. The source types need feature
//! `source`, the sink types feature `sink`.

use embassy_time::Duration;

use crate::phy::Rp;
use crate::units::Millivolts;

/// The lower end of tCCDebounce, 100 ms (USB Type-C).
const CC_DEBOUNCE_MIN: Duration = Duration::from_millis(100);
/// The upper end of tCCDebounce, 200 ms (USB Type-C).
const CC_DEBOUNCE_MAX: Duration = Duration::from_millis(200);

/// The config of a source port: the CC thresholds for each Rp level, and the
/// timing of attach and detach. `Port::new_source` checks it with `validate`.
#[cfg(feature = "source")]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SourcePortConfig {
    /// The thresholds while Rp is at the 3 A level (`Rp::SinkTxOk`).
    pub sink_tx_ok: CcThresholds,
    /// The thresholds while Rp is at the 1.5 A level (`Rp::SinkTxNg`).
    pub sink_tx_ng: CcThresholds,
    /// How often the lines are read while nothing is attached, 100 ms in
    /// `sim::PORT_CONFIG`.
    pub attach_poll: Duration,
    /// How long Rd has to stay before the attach counts (tCCDebounce).
    pub attach_debounce: Duration,
    /// How often an attached line is read again while no frame arrives,
    /// 50 ms in `sim::PORT_CONFIG`.
    pub detach_poll: Duration,
    /// Open readings in a row that make a detach; fewer are a glitch. A
    /// detach is seen about `detach_poll` times this after it happened:
    /// 100 ms with the 2 of `sim::PORT_CONFIG`.
    pub detach_readings: u8,
}

#[cfg(feature = "source")]
impl SourcePortConfig {
    /// Checks the thresholds' order for both Rp levels and the timing, in that
    /// order.
    ///
    /// # Errors
    ///
    /// Returns `Err` with the first problem found.
    pub fn validate(&self) -> Result<(), PortConfigError> {
        for (rp, thresholds) in [
            (Rp::SinkTxOk, &self.sink_tx_ok),
            (Rp::SinkTxNg, &self.sink_tx_ng),
        ] {
            if !(thresholds.ra_min < thresholds.rd_min && thresholds.rd_min < thresholds.open) {
                return Err(PortConfigError::ThresholdOrder(rp));
            }
        }
        Timing::from(self).validate()
    }
}

/// CC readings that sort a line, for one Rp level: below `ra_min` a short
/// (which must not get VCONN), below `rd_min` an Ra, below `open` a sink's
/// Rd, from `open` up nothing. They come from the board: its Rp, its ADC and
/// how much the load current lifts the ground.
#[cfg(feature = "source")]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CcThresholds {
    /// From here up and below `rd_min` a line reads Ra (a cable's e-marker);
    /// below it the line is a short.
    pub ra_min: Millivolts,
    /// Readings from here up and below `open` are a sink's Rd; below it, down
    /// to `ra_min`, they are an Ra.
    pub rd_min: Millivolts,
    /// Readings from here up are an open line, no sink's Rd.
    pub open: Millivolts,
}

#[cfg(feature = "source")]
impl CcThresholds {
    /// Whether `reading` is a sink's Rd: from `rd_min` up and below `open`.
    pub(crate) fn is_rd(&self, reading: Millivolts) -> bool {
        (self.rd_min..self.open).contains(&reading)
    }

    /// Whether `reading` is an Ra: from `ra_min` up and below `rd_min`.
    pub(crate) fn is_ra(&self, reading: Millivolts) -> bool {
        (self.ra_min..self.rd_min).contains(&reading)
    }
}

/// The config of a sink port: the thresholds for the source's Rp and for
/// VBUS, and the timing of attach and detach. `Port::new_sink` checks it
/// with `validate`.
#[cfg(feature = "sink")]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SinkPortConfig {
    /// The source's Rp levels as the board reads them.
    pub rp: RpThresholds,
    /// The VBUS thresholds of attach and detach. It is `None` if the board
    /// cannot read VBUS: attach and detach then go by Rp alone.
    pub vbus: Option<VbusThresholds>,
    /// How often the lines are read while nothing is attached, 100 ms in
    /// `sim::SINK_PORT_CONFIG`.
    pub attach_poll: Duration,
    /// How long Rp and VBUS have to stay before the attach counts
    /// (tCCDebounce).
    pub attach_debounce: Duration,
    /// How often an attached line is read again while no frame arrives,
    /// 50 ms in `sim::SINK_PORT_CONFIG`.
    pub detach_poll: Duration,
    /// Open readings in a row that make a detach; fewer are a glitch. A
    /// detach is seen about `detach_poll` times this after it happened:
    /// 100 ms with the 2 of `sim::SINK_PORT_CONFIG`.
    pub detach_readings: u8,
}

#[cfg(feature = "sink")]
impl SinkPortConfig {
    /// Checks the order of the Rp thresholds, of the VBUS thresholds when there
    /// are any, and the timing, in that order.
    ///
    /// # Errors
    ///
    /// Returns `Err` with the first problem found.
    pub fn validate(&self) -> Result<(), PortConfigError> {
        let rp = &self.rp;
        if !(rp.connect < rp.medium && rp.medium < rp.high && rp.high < rp.over) {
            return Err(PortConfigError::RpThresholdOrder);
        }
        if let Some(vbus) = &self.vbus
            && !(vbus.safe_0v < vbus.disconnect && vbus.disconnect < vbus.present)
        {
            return Err(PortConfigError::VbusThresholdOrder);
        }
        Timing::from(self).validate()
    }
}

/// A sink's Rd against the source's Rp (USB Type-C vRd): from `connect` up a
/// source is there, from `medium` up it offers 1.5 A, from `high` up 3 A
/// (Type-C's thresholds are 0.2, 0.66 and 1.23 V). The levels are also the
/// collision avoidance of PD: 3 A is SinkTxOk, 1.5 A SinkTxNG (5.2.2, Table
/// 5.1). Above
/// `over` a line holds no Rp (vRd-3.0 is at most 2.04 V): VBUS or a supply
/// on CC, or a node cut off from its Rd; the port does not attach while a
/// line reads so, and an attached line reading so is gone. They come from
/// the board's ADC, like the source's thresholds.
#[cfg(feature = "sink")]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RpThresholds {
    /// From here up a source's Rp is there (Default USB power).
    pub connect: Millivolts,
    /// From here up the source offers 1.5 A.
    pub medium: Millivolts,
    /// From here up the source offers 3 A.
    pub high: Millivolts,
    /// Above this a line holds no Rp; a reading equal to it still does.
    pub over: Millivolts,
}

/// VBUS as the sink reads it: from `present` up a source supplies vSafe5V
/// (min 4.75 V), under `disconnect` it is gone (Type-C vSinkDisconnect,
/// 3.67 V), under `safe_0v` it is off (vSafe0V, 0.8 V).
#[cfg(feature = "sink")]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct VbusThresholds {
    /// At or under this VBUS is off (`VbusLevel::Off`).
    pub safe_0v: Millivolts,
    /// Under this an attached sink counts VBUS as gone, unless a Hard Reset is
    /// under way.
    pub disconnect: Millivolts,
    /// From here up VBUS is present: needed to attach, and
    /// `VbusLevel::Present`.
    pub present: Millivolts,
}

/// What `validate` found wrong in a port config.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum PortConfigError {
    /// The thresholds of the given Rp level are not in the order `ra_min` <
    /// `rd_min` < `open`.
    ThresholdOrder(Rp),
    /// The Rp thresholds are not in the order `connect` < `medium` < `high` <
    /// `over`.
    RpThresholdOrder,
    /// The VBUS thresholds are not in the order `safe_0v` < `disconnect` <
    /// `present`.
    VbusThresholdOrder,
    /// `attach_debounce` is outside 100-200 ms, the range of tCCDebounce (USB
    /// Type-C).
    AttachDebounce,
    /// `attach_poll` or `detach_poll` is zero.
    ZeroPoll,
    /// `detach_readings` is zero.
    ZeroDetachReadings,
}

/// The timing every role shares. The fields are those of the same name in
/// `SourcePortConfig` and `SinkPortConfig`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) struct Timing {
    pub(crate) attach_poll: Duration,
    pub(crate) attach_debounce: Duration,
    pub(crate) detach_poll: Duration,
    pub(crate) detach_readings: u8,
}

impl Timing {
    /// Checks the timing. Returns `Err` for a debounce outside tCCDebounce, a
    /// zero poll or zero detach readings, in that order.
    fn validate(&self) -> Result<(), PortConfigError> {
        if !(CC_DEBOUNCE_MIN..=CC_DEBOUNCE_MAX).contains(&self.attach_debounce) {
            return Err(PortConfigError::AttachDebounce);
        }
        if self.attach_poll == Duration::from_ticks(0)
            || self.detach_poll == Duration::from_ticks(0)
        {
            return Err(PortConfigError::ZeroPoll);
        }
        if self.detach_readings == 0 {
            return Err(PortConfigError::ZeroDetachReadings);
        }
        Ok(())
    }
}

#[cfg(feature = "source")]
impl From<&SourcePortConfig> for Timing {
    fn from(config: &SourcePortConfig) -> Self {
        Timing {
            attach_poll: config.attach_poll,
            attach_debounce: config.attach_debounce,
            detach_poll: config.detach_poll,
            detach_readings: config.detach_readings,
        }
    }
}

#[cfg(feature = "sink")]
impl From<&SinkPortConfig> for Timing {
    fn from(config: &SinkPortConfig) -> Self {
        Timing {
            attach_poll: config.attach_poll,
            attach_debounce: config.attach_debounce,
            detach_poll: config.detach_poll,
            detach_readings: config.detach_readings,
        }
    }
}

error_texts!(PortConfigError {
    PortConfigError::ThresholdOrder(_) => "the CC thresholds of an Rp level are out of order",
    PortConfigError::RpThresholdOrder => "the Rp thresholds are out of order",
    PortConfigError::VbusThresholdOrder => "the VBUS thresholds are out of order",
    PortConfigError::AttachDebounce => "the attach debounce is outside tCCDebounce",
    PortConfigError::ZeroPoll => "a poll interval is zero",
    PortConfigError::ZeroDetachReadings => "the detach readings are zero",
});
