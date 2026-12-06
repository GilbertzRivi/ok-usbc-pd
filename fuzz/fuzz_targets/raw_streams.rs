//! What no line model makes: any intervals in any chunks straight into the
//! decoder, and any chunks of extended messages, in any order, into the
//! reassembly. The oracle: no panic; a packet the decoder gives fits a packet
//! and reads as a message or not without a panic; the reassembly holds at most
//! `MAX_EXTENDED_BYTES`, a chunk it refuses changes nothing, and a complete
//! block asks for no more chunks.

#![no_main]

#[path = "../../tests/support/mod.rs"]
mod support;

use libfuzzer_sys::arbitrary::{self, Arbitrary};
use libfuzzer_sys::fuzz_target;
use ok_usbc_pd::codec::decoder::{Decoder, Receive};
use ok_usbc_pd::codec::frame::{Frame, MAX_PAYLOAD, Sop};
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::extended::{Chunks, MAX_EXTENDED_BYTES};

/// One chunk of intervals from the PHY.
#[derive(Arbitrary, Debug)]
struct RawChunk {
    /// The intervals, in receive clock ticks (0 ends the frame).
    intervals: Vec<u16>,
    /// What `RxChunk::frame_ended` returns.
    ended: bool,
    /// What `RxChunk::overrun` returns.
    overrun: bool,
}

/// The fuzzer's input: chunks for the decoder, and messages (as bytes) for
/// the reassembly.
#[derive(Arbitrary, Debug)]
struct Input {
    chunks: Vec<RawChunk>,
    messages: Vec<Vec<u8>>,
}

fuzz_target!(|input: Input| {
    let all = [
        Sop::Sop,
        Sop::SopPrime,
        Sop::SopDoublePrime,
        Sop::SopPrimeDebug,
        Sop::SopDoublePrimeDebug,
    ];
    let mut decoder = Decoder::new(support::RX_TICK_HZ, Receive::new(&all).with_cable_reset());
    for raw in &input.chunks {
        let intervals: Vec<u32> = raw
            .intervals
            .iter()
            .map(|&ticks| u32::from(ticks))
            .collect();
        let chunk = support::Chunk {
            intervals: &intervals,
            ended: raw.ended,
            overrun: raw.overrun,
        };
        if let Some(Ok(Frame::Packet(packet))) = decoder.feed(&chunk) {
            assert!(packet.payload().len() <= MAX_PAYLOAD);
            let _ = Message::from_packet(&packet);
        }
    }

    let mut chunks: Option<Chunks> = None;
    for bytes in &input.messages {
        let Some(message) = Message::from_bytes(bytes) else {
            continue;
        };
        match &mut chunks {
            None => chunks = Chunks::start(&message),
            Some(reassembly) => {
                let before = reassembly.data().len();
                if reassembly.add(&message).is_err() {
                    assert_eq!(reassembly.data().len(), before);
                }
            }
        }
        if let Some(reassembly) = &chunks {
            assert!(reassembly.data().len() <= MAX_EXTENDED_BYTES);
            if reassembly.is_complete() {
                assert_eq!(reassembly.wanted(), None);
                chunks = None;
            }
        }
    }
});
