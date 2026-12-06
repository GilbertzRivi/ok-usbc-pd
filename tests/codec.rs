//! The codec against itself: shortcuts give what the layers give step by step.

#[cfg(feature = "defmt")]
mod defmt_host;

mod support;

use ok_usbc_pd::codec::bmc::HalfBits;
use ok_usbc_pd::codec::frame::{Frame, Packet, Reset, Sop};
use ok_usbc_pd::codec::symbol::Symbols;
use rand::rngs::StdRng;
use rand::{RngExt, SeedableRng};

/// Every `Sop` kind.
const SOPS: [Sop; 5] = [
    Sop::Sop,
    Sop::SopPrime,
    Sop::SopDoublePrime,
    Sop::SopPrimeDebug,
    Sop::SopDoublePrimeDebug,
];

/// The crate's own behaviour, not a rule of the spec: the shortcut from a
/// frame to half-bits gives what the layers give step by step, through the
/// symbols.
#[test]
fn half_bits_from_frame_equal_the_layers() {
    let mut rng = StdRng::seed_from_u64(20);
    let mut frames = vec![Frame::Reset(Reset::Hard), Frame::Reset(Reset::Cable)];
    for _ in 0..5_000 {
        let len = rng.random_range(0..=30);
        let payload: Vec<u8> = (0..len).map(|_| rng.random()).collect();
        let sop = SOPS[rng.random_range(0..SOPS.len())];
        frames.push(Frame::Packet(Packet::new(sop, &payload).unwrap()));
    }
    for frame in &frames {
        assert_eq!(
            HalfBits::from(frame),
            HalfBits::from(&Symbols::from(frame)),
            "{frame:?}"
        );
    }
}
