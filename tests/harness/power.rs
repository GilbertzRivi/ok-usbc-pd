//! A power path in virtual time for the supervisor: a converter whose output
//! slews to its setpoint, a switch, a discharge, a resistive load, a current
//! limit, and faults a test can set.

use std::cell::RefCell;

use embassy_time::{Duration, Instant, Timer};
use ok_usbc_pd::power::{
    Converter, ConverterError, Discharge, PowerSense, Thermal, VbusSwitch, Watchdog,
};
use ok_usbc_pd::protect::{CcProtected, DirectPin, OpenAtReset, VbusTvs};
use ok_usbc_pd::units::{DeciCelsius, Milliamps, Millivolts};

/// How fast the output rises to the set-point, in mV per us.
const RISE: f64 = 10.0;
/// How fast the discharge pulls the output down to the set-point, in mV per us.
const DISCHARGE: f64 = 10.0;
/// How fast the output falls without the discharge, in mV per us. It only
/// sinks into the converter's own load.
const SAG: f64 = 0.01;
/// The time constant, in us, of the decay of VBUS at the open port: it decays
/// through the sink's load and the bleeder.
const BLEED_TAU: f64 = 10_000.0;

/// The state of the simulated power path. `update` moves it to the current
/// time.
pub struct Path {
    /// The voltage the converter was set to, in mV.
    pub setpoint: f64,
    /// The current limit the converter was set to, in mA.
    pub limit: f64,
    /// The converter's output, in mV.
    pub output: f64,
    /// The voltage on the port's VBUS, in mV.
    pub vbus: f64,
    /// True while the VBUS switch is closed.
    pub switch: bool,
    /// True while the discharge is on.
    pub discharge: bool,
    /// The sink's load in ohms while the switch is closed.
    pub load: Option<f64>,
    /// The load takes this many times what it was set to: a sink over its
    /// contract.
    pub overdraw: f64,
    /// What `Converter::limits_current` returns. When false, a load over the
    /// limit does not pull the output down.
    pub limits_current: bool,
    /// Makes `set_voltage` and `set_current_limit` return an error.
    pub fail_writes: bool,
    /// How long `set_voltage` takes, as on a slow bus.
    pub write_delay: Duration,
    /// Something else drives VBUS at this voltage, in mV. It is `None` when
    /// nothing else does.
    pub foreign_vbus: Option<f64>,
    /// Added to the output: a converter that overshoots or runs away.
    pub offset: f64,
    /// Added to what the converter sense reads: a board's ADC error.
    pub reading_offset: f64,
    /// What the temperature sense reads. It is `None` when there is no sense.
    pub temperature: Option<DeciCelsius>,
    /// A board's averaged current, as the test sets it. It is `None` when the
    /// board has no average.
    pub average: Option<Milliamps>,
    /// A board's steadied VBUS reading. It is `None` when the board has no
    /// average.
    pub average_vbus: Option<Millivolts>,
    /// A board's steadied converter reading. It is `None` when the board has
    /// no average.
    pub average_converter: Option<Millivolts>,
    /// What the current sense reads with the switch open. It is `None` when
    /// it reads nothing.
    pub open_reading: Option<Milliamps>,
    /// Set by `Watchdog::start`.
    pub watchdog_started: bool,
    /// How many times `Watchdog::feed` was called.
    pub feeds: u32,
    /// How many times the discharge went on.
    pub discharges: u32,
    /// Every time the switch closed: the time and VBUS just before.
    pub closes: Vec<(Instant, f64)>,
    /// The time of the last `update`.
    updated: Instant,
}

/// The simulated power path of one port. `part` gives the handle that
/// implements the traits of the power supervisor.
pub struct PowerSim {
    pub path: RefCell<Path>,
}

impl PowerSim {
    pub fn new() -> Self {
        PowerSim {
            path: RefCell::new(Path {
                setpoint: 0.0,
                limit: 0.0,
                output: 0.0,
                vbus: 0.0,
                switch: false,
                discharge: false,
                load: None,
                overdraw: 1.0,
                limits_current: true,
                fail_writes: false,
                write_delay: Duration::from_ticks(0),
                foreign_vbus: None,
                offset: 0.0,
                reading_offset: 0.0,
                temperature: None,
                average: None,
                average_vbus: None,
                average_converter: None,
                open_reading: None,
                watchdog_started: false,
                feeds: 0,
                discharges: 0,
                closes: Vec::new(),
                updated: Instant::from_ticks(0),
            }),
        }
    }

    /// Runs `change` on the path after moving it to the current time.
    pub fn with<R>(&self, change: impl FnOnce(&mut Path) -> R) -> R {
        let mut path = self.path.borrow_mut();
        path.update();
        change(&mut path)
    }

    /// A handle that implements the power supervisor's traits on this path.
    pub fn part(&self) -> Part<'_> {
        Part(self)
    }
}

impl Default for PowerSim {
    fn default() -> Self {
        Self::new()
    }
}

impl Path {
    /// Moves the path from the time of the last update to now: the output
    /// follows the set-point, the current limit and the discharge, and VBUS
    /// follows the output, the foreign voltage or the decay.
    fn update(&mut self) {
        let now = Instant::now();
        // Saturating: parts are touched at construction, before `run` sets
        // the clock back to 0 for the next test on this thread.
        let dt = now.saturating_duration_since(self.updated).as_micros() as f64;
        self.updated = now;
        let target = self.setpoint + self.offset;
        // The discharge pulls the output down to the set-point, where the
        // converter sources into it and holds.
        if self.discharge {
            self.output = (self.output - DISCHARGE * dt).max(target);
        } else if self.output < target {
            self.output = (self.output + RISE * dt).min(target);
        } else {
            self.output = (self.output - SAG * dt).max(target);
        }
        // A load over the limit pulls the output down to limit x load
        // (mV / ohm = mA).
        if let (true, Some(ohms)) = (self.switch, self.ohms())
            && self.limits_current
            && self.output / ohms > self.limit
        {
            self.output = self.limit * ohms;
        }
        self.vbus = match (self.foreign_vbus, self.switch) {
            (Some(foreign), _) => foreign,
            (None, true) => self.output,
            (None, false) => self.vbus * (-dt / BLEED_TAU).exp(),
        };
    }

    /// The load's resistance in ohms with `overdraw` applied. Returns `None`
    /// while there is no load.
    fn ohms(&self) -> Option<f64> {
        self.load.map(|ohms| ohms / self.overdraw)
    }

    /// The current in mA the sense reads: `open_reading` with the switch
    /// open, else the output over the load. Returns `None` for an open switch
    /// without `open_reading` and for a closed one without a load.
    fn current(&self) -> Option<Milliamps> {
        if !self.switch {
            return self.open_reading;
        }
        let ohms = self.ohms()?;
        Some(Milliamps((self.output / ohms) as u32))
    }
}

/// A handle to a `PowerSim` that implements the power traits.
#[derive(Clone, Copy)]
pub struct Part<'a>(&'a PowerSim);

impl VbusSwitch for Part<'_> {
    fn close(&mut self) {
        self.0.with(|path| {
            let vbus = path.vbus;
            path.closes.push((Instant::now(), vbus));
            path.switch = true;
        });
    }

    fn open(&mut self) {
        self.0.with(|path| path.switch = false);
    }

    fn is_closed(&self) -> bool {
        self.0.path.borrow().switch
    }
}

impl Discharge for Part<'_> {
    fn set(&mut self, on: bool) {
        self.0.with(|path| {
            if on && !path.discharge {
                path.discharges += 1;
            }
            path.discharge = on;
        });
    }
}

impl Converter for Part<'_> {
    async fn set_voltage(&mut self, voltage: Millivolts) -> Result<(), ConverterError> {
        let delay = self.0.with(|path| path.write_delay);
        if delay > Duration::from_ticks(0) {
            Timer::after(delay).await;
        }
        self.0.with(|path| {
            if path.fail_writes {
                return Err(ConverterError);
            }
            path.setpoint = f64::from(voltage.0);
            Ok(())
        })
    }

    async fn set_current_limit(&mut self, limit: Milliamps) -> Result<(), ConverterError> {
        self.0.with(|path| {
            if path.fail_writes {
                return Err(ConverterError);
            }
            path.limit = f64::from(limit.0);
            Ok(())
        })
    }

    fn limits_current(&self) -> bool {
        self.0.path.borrow().limits_current
    }
}

impl PowerSense for Part<'_> {
    async fn vbus(&mut self) -> Millivolts {
        self.0.with(|path| Millivolts(path.vbus as u32))
    }

    async fn converter(&mut self) -> Millivolts {
        self.0
            .with(|path| Millivolts((path.output + path.reading_offset).max(0.0) as u32))
    }

    async fn current(&mut self) -> Option<Milliamps> {
        self.0.with(|path| path.current())
    }

    fn average_current(&self) -> Option<Milliamps> {
        self.0.with(|path| path.average)
    }

    fn average_vbus(&self) -> Option<Millivolts> {
        self.0.with(|path| path.average_vbus)
    }

    fn average_converter(&self) -> Option<Millivolts> {
        self.0.with(|path| path.average_converter)
    }
}

impl Thermal for Part<'_> {
    async fn temperature(&mut self) -> Option<DeciCelsius> {
        self.0.with(|path| path.temperature)
    }
}

impl Watchdog for Part<'_> {
    fn start(&mut self) {
        self.0.with(|path| path.watchdog_started = true);
    }

    fn feed(&mut self) {
        self.0.with(|path| path.feeds += 1);
    }
}

impl OpenAtReset for Part<'_> {}
impl DirectPin for Part<'_> {}

/// Implements the protection traits `VbusTvs` and `CcProtected`; `Part`
/// implements `OpenAtReset` and `DirectPin`.
pub struct Board;

impl VbusTvs for Board {}
impl CcProtected for Board {}
