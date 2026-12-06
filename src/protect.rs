//! Declarations of the board's protections that the supervisor cannot see
//! in its readings.
//!
//! The traits are markers without methods. Implementing one is downstream's
//! statement that the board has that protection in hardware. The crate
//! cannot check it and does not try: a false `impl` compiles and runs, and
//! the responsibility is downstream's. The traits exist so that
//! `Supervisor::new` does not compile until each protection has been
//! declared on purpose: the switch must be `OpenAtReset` and `DirectPin`,
//! the discharge `DirectPin`, and the board `VbusTvs` and `CcProtected`.
//! Part of feature `source`. `power::FakePart` (feature `fake-power`)
//! declares all four, because a stand-in has nothing to protect.

/// Implement this only if the switch is open whenever the MCU is in reset
/// or not driving it, so a hung or restarting firmware cannot leave VBUS on
/// the port.
pub trait OpenAtReset {}

/// Implement this only if the part is driven straight from an MCU pin,
/// never through I2C or a port expander, which can hang with the switch
/// closed.
pub trait DirectPin {}

/// Implement this only if a TVS on VBUS clamps above the highest voltage
/// the port offers.
pub trait VbusTvs {}

/// Implement this only if the CC lines are protected against VBUS (pass
/// transistors or a CC protection part), so a short of CC to 20 V does not
/// reach the MCU.
pub trait CcProtected {}
