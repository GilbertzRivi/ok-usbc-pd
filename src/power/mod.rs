//! The power path supervisor: the only owner of the VBUS switch, the
//! discharge and the converter, and the only code that closes the switch.
//! Requests of the engine are applied step by step with a check after each
//! step; between them a tick checks the readings. The board's own parts
//! (DAC formulas, current sensor, ADC calibration, shunt compensation,
//! energy) stay downstream, behind the traits below.
//!
//! Feature `source`. The `Supervisor` runs in its own task (`Supervisor::run`)
//! and talks to the source engine through a `PowerLink`: the engine holds a
//! `PowerHandle` and sends `PowerRequest`s, the supervisor answers with
//! `PowerReport`s and publishes `Telemetry`. Besides the requests the
//! supervisor checks the readings every tick (20 ms): overvoltage, VBUS
//! under the target, running into the current limit, VBUS with the switch
//! open. It reads the temperature at most every 500 ms and feeds the
//! hardware watchdog while the heartbeats it watches move. The limits it
//! checks against come from `PowerConfig`. The voltages and times it uses are
//! those of PD 3.2 chapter 4: vSafe0V and tSafe0V (Table 4.8), PPS Current
//! Limit mode and vPpsShutdown (4.1.3.2.2, Table 4.6), the protections of
//! 4.1.5.

mod config;
#[cfg(feature = "fake-power")]
mod fake;
mod link;
mod supervisor;

pub use config::{PowerConfig, PowerConfigError, ThermalConfig, Tolerance};
#[cfg(feature = "fake-power")]
pub use fake::{FakePart, FakePower};
pub use link::{
    Fault, FaultKind, PowerError, PowerHandle, PowerLink, PowerReport, PowerRequest, PowerState,
    SupplyRange, Telemetry, ThermalState,
};
pub use supervisor::{PowerPath, Supervisor, Watched, next_thermal};

use crate::units::{DeciCelsius, Milliamps, Millivolts};

/// The switch between the converter and the port's VBUS. Only the supervisor
/// calls `close`.
pub trait VbusSwitch {
    /// Connects the converter to the port's VBUS.
    fn close(&mut self);
    /// Disconnects the converter from the port's VBUS.
    fn open(&mut self);
    /// Whether the switch is closed now. The supervisor reads it to see if a
    /// request has to close the switch and if an Off has to open it.
    fn is_closed(&self) -> bool;
}

/// The path that pulls the output down.
pub trait Discharge {
    /// Turns the discharge on or off. The supervisor turns it on while the
    /// output falls to a lower target (a lower voltage, Off, a fault) and
    /// off again when it is done.
    fn set(&mut self, on: bool);
}

/// The converter could not confirm a write (`Converter::set_voltage`,
/// `Converter::set_current_limit`), or its `Converter::tick` failed.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ConverterError;

/// The converter, whose output voltage and current limit the supervisor
/// programs. The single-threaded executors this runs on need no Send futures.
#[allow(async_fn_in_trait)]
pub trait Converter {
    /// Programs the output voltage.
    ///
    /// # Errors
    ///
    /// Returns `Err` if the converter did not take the value; the supervisor
    /// treats that as `Fault::ConverterWrite` where it checks the result.
    async fn set_voltage(&mut self, voltage: Millivolts) -> Result<(), ConverterError>;
    /// Programs the output current limit.
    ///
    /// # Errors
    ///
    /// As for `set_voltage`.
    async fn set_current_limit(&mut self, limit: Milliamps) -> Result<(), ConverterError>;

    /// Whether the converter holds the current at the limit it was given.
    /// Without that, running into a limit cannot be told from the readings.
    fn limits_current(&self) -> bool;

    /// Runs on every tick, for what the board does on its own, such as raising
    /// the output by the drop on a shunt while Ready and not current limited.
    ///
    /// # Errors
    ///
    /// Returns `Err` if that failed; an error while Ready is a fault.
    async fn tick(&mut self, _telemetry: &Telemetry) -> Result<(), ConverterError> {
        Ok(())
    }
}

/// The readings of the power path: VBUS, the converter's output and the load
/// current. The supervisor checks every limit against these.
#[allow(async_fn_in_trait)]
pub trait PowerSense {
    /// VBUS behind the switch, for the checks against the target.
    async fn vbus(&mut self) -> Millivolts;

    /// VBUS for the vSafe0V checks with the switch open: a calibration
    /// fitted to the working voltages can be off near 0 V, so a board may
    /// read this differently (the raw divider reading, say).
    async fn vbus_near_zero(&mut self) -> Millivolts {
        self.vbus().await
    }

    /// The converter's output voltage. The transition checks, the discharge
    /// and the overvoltage check of the converter use it.
    async fn converter(&mut self) -> Millivolts;

    /// The load current of this moment, for the current limit detection.
    /// Returns `None` if the board has no current sensor.
    async fn current(&mut self) -> Option<Milliamps>;

    /// The load current averaged for telemetry (display, energy, PPS_Status),
    /// where a single reading can be low under a pulsing load. Returns `None`
    /// if the board does not average it; the telemetry then shows `current`.
    fn average_current(&self) -> Option<Milliamps> {
        None
    }

    /// VBUS (a `vbus` reading, before `port_vbus`) and the converter steadied
    /// for telemetry, where single readings jump with the ripple under load;
    /// the checks against the target never see them. Returns `None` if the
    /// board does not steady them; the telemetry then shows the last reading.
    fn average_vbus(&self) -> Option<Millivolts> {
        None
    }

    /// The converter's output steadied for telemetry, like `average_vbus`.
    /// Returns `None` if the board does not steady it; the telemetry then shows
    /// the last reading.
    fn average_converter(&self) -> Option<Millivolts> {
        None
    }

    /// VBUS as the sink sees it, from a `vbus` reading: less what the board
    /// loses between its divider and the connector (a shunt in the ground).
    fn port_vbus(&self, vbus: Millivolts) -> Millivolts {
        vbus
    }
}

/// The temperature sensor of the converter.
#[allow(async_fn_in_trait)]
pub trait Thermal {
    /// The converter's temperature. Returns `None` while the sensor reads
    /// nothing sane.
    async fn temperature(&mut self) -> Option<DeciCelsius>;
}

/// A `Thermal` for a board without a temperature sensor: it reads `None`.
#[derive(Clone, Copy, Debug, Default)]
pub struct NoThermal;

impl Thermal for NoThermal {
    async fn temperature(&mut self) -> Option<DeciCelsius> {
        None
    }
}

/// The hardware watchdog, fed on every supervisor tick (20 ms) while the
/// watched heartbeats are fresh. A request in progress holds the tick back:
/// turning VBUS off can take up to ~1.6 s (discharge, tSafe0V, a fault's
/// discharge), so the hardware timeout has to be longer than that.
pub trait Watchdog {
    /// Starts the hardware watchdog. `Supervisor::run` calls it once, after
    /// the converter was set to idle and before the first tick.
    fn start(&mut self);
    /// Resets the hardware watchdog's timeout.
    fn feed(&mut self);
}

/// A `Watchdog` for a board without a hardware watchdog: it does nothing.
#[derive(Clone, Copy, Debug, Default)]
pub struct NoWatchdog;

impl Watchdog for NoWatchdog {
    fn start(&mut self) {}
    fn feed(&mut self) {}
}
