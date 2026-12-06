//! The board's side of the sink (feature `sink`): what the load may draw
//! from VBUS (`SinkDraw`) and the trait the engine calls to set it
//! (`SinkPower`). Limits follow Sink Standby (4.2.3), the USB Type-C current
//! and the contract's Operating Current (Table 6.19, Table 6.21).

use crate::port::RpCurrent;
use crate::units::{Milliamps, Millivolts};

/// What the sink's load may draw from VBUS.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SinkDraw {
    /// Sink Standby (iSnkStdby, 500 mA at most): while the voltage changes,
    /// in a Hard Reset, without a source.
    Standby,
    /// vSafe5V at what the source's Rp offers (USB Type-C), before a
    /// contract or from a source without PD.
    TypeC(RpCurrent),
    /// What an Explicit Contract allows: the voltage on VBUS and the most
    /// the load may draw from it. Within a transition the engine also uses
    /// it for a lower current at the old voltage.
    Contract {
        /// The voltage on VBUS.
        voltage: Millivolts,
        /// The most the load may draw.
        current: Milliamps,
    },
}

/// The board's load switch and whatever limits its draw. The engine calls it
/// at each change, within tSnkStdby (15 ms) of an Accept and tSnkNewPower
/// (15 ms) of a PS_RDY, and waits for it: `set` returns within a few ms. A
/// check that takes longer (VBUS at the new voltage, say) belongs in a task
/// of its own; the source's next message comes within tens of ms.
#[allow(async_fn_in_trait)]
pub trait SinkPower {
    /// Limits the load to `draw`. The engine waits for it to return.
    async fn set(&mut self, draw: SinkDraw);
}
