//! A stand-in for the source's power path, for benches and tests: the port,
//! the engine and the supervisor run their states and nothing switches VBUS.
//! Every part reads back what it was told: VBUS is the setpoint while the
//! "switch" is closed and 0 V while it is open. It declares every protection
//! of `protect`, because there is nothing to protect; it must never stand in
//! for a real power path. Feature `fake-power`.

use core::cell::Cell;

use super::{Converter, ConverterError, Discharge, PowerSense, VbusSwitch};
use crate::protect::{CcProtected, DirectPin, OpenAtReset, VbusTvs};
use crate::units::{Milliamps, Millivolts};

/// The state of a power path that is not there: the setpoint last written
/// to the converter and whether the switch is closed. `part` hands out the
/// parts that read and write it. It holds `Cell`s, so it is not `Sync`.
pub struct FakePower {
    /// The voltage last written with `Converter::set_voltage`, which the
    /// readings give back.
    setpoint: Cell<Millivolts>,
    /// Whether the "switch" is closed.
    closed: Cell<bool>,
}

impl FakePower {
    /// A power path with the switch open and the setpoint 0 mV.
    pub const fn new() -> Self {
        FakePower {
            setpoint: Cell::new(Millivolts(0)),
            closed: Cell::new(false),
        }
    }

    /// One part for each place of `PowerPath` and for the board.
    pub fn part(&self) -> FakePart<'_> {
        FakePart(self)
    }
}

impl Default for FakePower {
    fn default() -> Self {
        Self::new()
    }
}

/// One part of a `FakePower`. It stands in for the switch, the discharge,
/// the converter and the readings (`VbusSwitch`, `Discharge`, `Converter`,
/// `PowerSense`) and declares every protection of `protect`.
///
/// The discharge and the current limit do nothing,
/// `Converter::limits_current` is `false` and `PowerSense::current` is
/// `None`. `PowerSense::converter` reads the setpoint. Every write of the
/// converter succeeds.
#[derive(Clone, Copy)]
pub struct FakePart<'a>(&'a FakePower);

impl VbusSwitch for FakePart<'_> {
    fn close(&mut self) {
        self.0.closed.set(true);
    }

    fn open(&mut self) {
        self.0.closed.set(false);
    }

    fn is_closed(&self) -> bool {
        self.0.closed.get()
    }
}

impl Discharge for FakePart<'_> {
    fn set(&mut self, _on: bool) {}
}

impl Converter for FakePart<'_> {
    async fn set_voltage(&mut self, voltage: Millivolts) -> Result<(), ConverterError> {
        self.0.setpoint.set(voltage);
        Ok(())
    }

    async fn set_current_limit(&mut self, _limit: Milliamps) -> Result<(), ConverterError> {
        Ok(())
    }

    fn limits_current(&self) -> bool {
        false
    }
}

impl PowerSense for FakePart<'_> {
    async fn vbus(&mut self) -> Millivolts {
        if self.0.closed.get() {
            self.0.setpoint.get()
        } else {
            Millivolts(0)
        }
    }

    async fn converter(&mut self) -> Millivolts {
        self.0.setpoint.get()
    }

    async fn current(&mut self) -> Option<Milliamps> {
        None
    }
}

impl OpenAtReset for FakePart<'_> {}
impl DirectPin for FakePart<'_> {}
impl VbusTvs for FakePart<'_> {}
impl CcProtected for FakePart<'_> {}
