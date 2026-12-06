//! `source_sink` with EPR on both ends (feature `experimental-epr`): every
//! choice of `scenario::run_epr` from the fuzzer's input, the cable among
//! them (a passive EPR one, a 20 V one, an active one with a SOP'' plug, no
//! e-marker), EPR Fixed and AVS wants next to the SPR ones. The scenario's
//! checks are the oracle, EPR Mode agreed on by both ends among them.

#![no_main]

#[path = "../../tests/harness/mod.rs"]
mod harness;

use std::ops::Range;

use embassy_time::Duration;
use harness::scenario::{self, Dice};
use libfuzzer_sys::arbitrary::Unstructured;
use libfuzzer_sys::fuzz_target;

/// Virtual time per run at most; the input usually runs out first.
const LENGTH: Duration = Duration::from_secs(30);

/// The fuzzer's input as the scenario's `Dice`: `pick` reads an integer from
/// it, and takes the start of the range when that fails.
struct Input<'a>(Unstructured<'a>);

impl Dice for Input<'_> {
    fn pick(&mut self, range: Range<u32>) -> u32 {
        self.0
            .int_in_range(range.start..=range.end - 1)
            .unwrap_or(range.start)
    }

    fn exhausted(&self) -> bool {
        self.0.is_empty()
    }
}

fuzz_target!(|data: &[u8]| {
    scenario::run_epr(&mut Input(Unstructured::new(data)), 0, LENGTH);
});
