//! Frames recorded on the CC line of real sinks (a CC logic analyzer at
//! 3.27-5.33 MS/s), as edge intervals in 25 ns ticks. Each
//! test names what the sink did that a frame built by the lib would not.

#[cfg(feature = "defmt")]
mod defmt_host;

mod support;

use ok_usbc_pd::codec::decoder::{Decoder, Receive};
use ok_usbc_pd::codec::frame::{Frame, Sop};
use support::{RX_TICK_HZ, decode_whole};

/// A `Receive` that takes SOP and SOP', no Cable Reset. Hard Reset is always
/// taken.
const SOP_ONLY: Receive = Receive::new(&[Sop::Sop, Sop::SopPrime]);

/// A 9 V Qi charger, its first Request after the caps (capture
/// 2026-10-11 22:46:50, 3068.823 ms): the preamble opens with two 0 bits
/// (65 bits; 5.4: 64, alternating from 0). The old firmware searched
/// the whole frame for the ordered set and took it; the lib looks for it
/// within 30 bits of the end of the preamble, so it must not take the
/// first two intervals for that end.
const PREAMBLE_OPENS_WITH_00: [u32; 294] = [
    103, 134, 66, 66, 133, 67, 66, 133, 65, 66, 134, 67, 66, 134, 65, 68, 133, 67, 67, 131, 68, 67,
    132, 68, 65, 133, 67, 67, 133, 67, 65, 133, 67, 68, 132, 67, 67, 133, 67, 67, 132, 68, 66, 133,
    67, 66, 133, 67, 66, 134, 66, 67, 132, 68, 66, 134, 66, 67, 132, 68, 66, 134, 66, 67, 133, 67,
    66, 132, 67, 66, 133, 67, 66, 134, 66, 68, 133, 66, 67, 133, 66, 68, 132, 67, 66, 133, 66, 68,
    132, 68, 66, 134, 66, 66, 132, 68, 66, 134, 132, 134, 65, 67, 67, 67, 133, 133, 133, 67, 66,
    66, 67, 133, 133, 133, 66, 67, 67, 67, 67, 67, 132, 134, 132, 66, 66, 133, 133, 67, 66, 133,
    66, 67, 133, 67, 66, 134, 65, 68, 133, 134, 66, 67, 67, 67, 67, 67, 65, 67, 66, 67, 132, 134,
    66, 67, 132, 134, 65, 68, 131, 68, 66, 134, 65, 67, 133, 66, 67, 67, 67, 67, 65, 67, 66, 134,
    132, 67, 65, 134, 66, 67, 66, 67, 132, 68, 66, 68, 65, 67, 66, 66, 66, 67, 66, 67, 66, 134,
    132, 66, 67, 67, 66, 67, 66, 66, 67, 134, 65, 67, 66, 67, 66, 67, 66, 67, 132, 134, 66, 66,
    133, 66, 68, 133, 132, 67, 66, 67, 67, 67, 66, 67, 66, 67, 66, 67, 66, 134, 66, 67, 66, 66, 67,
    67, 132, 67, 66, 134, 66, 67, 132, 66, 67, 66, 66, 68, 65, 134, 132, 66, 67, 134, 65, 67, 67,
    67, 66, 67, 132, 67, 67, 67, 66, 132, 133, 66, 67, 132, 66, 66, 134, 67, 66, 67, 65, 67, 66,
    134, 66, 67, 132, 67, 66, 67, 66, 133,
];

/// The sink's retry of the same Request, 1.3 ms later, with a clean
/// preamble.
const RETRY: [u32; 294] = [
    170, 68, 66, 134, 66, 66, 133, 67, 66, 133, 66, 67, 132, 67, 67, 134, 66, 67, 132, 67, 67, 134,
    66, 67, 133, 67, 66, 133, 66, 68, 133, 67, 66, 133, 66, 68, 132, 68, 65, 133, 67, 66, 133, 67,
    66, 134, 66, 66, 132, 67, 65, 134, 66, 67, 132, 66, 66, 134, 66, 67, 132, 68, 66, 133, 67, 67,
    132, 67, 67, 134, 66, 68, 132, 66, 67, 133, 66, 66, 133, 67, 66, 134, 65, 67, 132, 67, 66, 133,
    66, 68, 132, 67, 66, 133, 66, 67, 132, 132, 133, 67, 66, 67, 66, 133, 133, 133, 66, 66, 67, 66,
    133, 134, 132, 67, 67, 67, 65, 66, 67, 134, 133, 133, 66, 67, 133, 134, 65, 66, 133, 67, 66,
    133, 66, 67, 133, 67, 66, 134, 132, 68, 66, 66, 66, 67, 66, 67, 67, 67, 65, 135, 133, 66, 66,
    133, 132, 68, 67, 133, 66, 66, 133, 68, 66, 134, 65, 67, 66, 67, 66, 67, 66, 67, 132, 134, 66,
    67, 132, 67, 66, 68, 65, 134, 66, 67, 67, 66, 67, 68, 65, 66, 67, 67, 66, 67, 132, 133, 67, 67,
    66, 66, 66, 68, 66, 67, 133, 66, 66, 66, 67, 67, 66, 68, 66, 133, 132, 66, 67, 134, 65, 67,
    133, 133, 65, 66, 67, 67, 66, 67, 66, 67, 66, 68, 65, 67, 133, 67, 66, 67, 67, 67, 66, 133, 67,
    67, 133, 67, 66, 135, 64, 67, 66, 68, 66, 67, 132, 133, 66, 68, 132, 68, 66, 66, 67, 66, 66,
    134, 66, 67, 66, 67, 132, 134, 66, 67, 132, 66, 66, 134, 66, 66, 66, 66, 67, 67, 132, 68, 65,
    133, 67, 67, 66, 66, 133, 134,
];

/// Decodes `intervals` into a packet on SOP and returns its payload. It panics
/// for any other result.
fn packet(intervals: &[u32]) -> Vec<u8> {
    let mut decoder = Decoder::new(RX_TICK_HZ, SOP_ONLY);
    match decode_whole(&mut decoder, intervals) {
        Ok(Frame::Packet(packet)) => {
            assert_eq!(packet.sop(), Sop::Sop);
            packet.payload().to_vec()
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn preamble_opening_with_two_zeros_5_3_1_1_1() {
    let retry = packet(&RETRY);
    // Request, PD 2.0, Sink/UFP, PDO #2 at 5 A (RDO 0x2007d1f4).
    assert_eq!(retry[..2], [0x42, 0x10]);
    assert_eq!(retry[2..6], 0x2007_d1f4u32.to_le_bytes());
    assert_eq!(packet(&PREAMBLE_OPENS_WITH_00), retry);
}
