//! The source against the sink with random things happening
//! (`harness/scenario.rs`, which the fuzz target `source_sink` runs too).
//!
//! SEEDS sets how many runs (default 20), FIRST_SEED the first, TRACE=1
//! prints everything. `random_epr_source_against_sink` runs the same with
//! EPR on both ends (`scenario::run_epr`, fuzz target `source_sink_epr`).

#[cfg(feature = "defmt")]
mod defmt_host;

mod harness;

use embassy_time::Duration;
use rand::SeedableRng;
use rand::rngs::StdRng;

/// The length of one run in virtual time, for both tests.
const LENGTH: Duration = Duration::from_secs(40);

/// The crate's own behaviour, not a rule of the spec: the lib's source and
/// sink with random things happening never fall out of step, and agree after
/// a quiet spell (the checks are in `harness/scenario.rs`).
#[test]
fn random_source_against_sink() {
    let seeds: u64 = std::env::var("SEEDS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(20);
    let first: u64 = std::env::var("FIRST_SEED")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    for seed in first..first + seeds {
        let result = std::panic::catch_unwind(|| {
            harness::scenario::run(&mut StdRng::seed_from_u64(seed), seed, LENGTH)
        });
        assert!(result.is_ok(), "seed {seed}");
    }
}

/// The crate's own behaviour, not a rule of the spec: as
/// `random_source_against_sink`, with EPR on both ends and a random cable.
#[test]
fn random_epr_source_against_sink() {
    let seeds: u64 = std::env::var("SEEDS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(20);
    let first: u64 = std::env::var("FIRST_SEED")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    for seed in first..first + seeds {
        let result = std::panic::catch_unwind(|| {
            harness::scenario::run_epr(&mut StdRng::seed_from_u64(seed), seed, LENGTH)
        });
        assert!(result.is_ok(), "seed {seed}");
    }
}
