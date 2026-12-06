//! Frames through a line model into the decoder. Inside the limits of
//! Tables 5.8 and 5.9 every frame has to come back as it was sent. With
//! damage on top the decoder may reject it, but a packet that comes out is
//! the one sent (the CRC), and a reset only comes out when the damage was
//! where the ordered set is: resets have no CRC, and damage there can draw
//! a real reset on the line. Damage in the payload alone never gives one.
//! With a long buffer lent (feature `raw`) the same holds, and whatever does
//! not come out as a `Packet` comes as a `Frame::Long` within the buffer.

#![no_main]

#[path = "../../tests/support/mod.rs"]
mod support;

use libfuzzer_sys::arbitrary::{self, Arbitrary};
use libfuzzer_sys::fuzz_target;
use ok_usbc_pd::codec::bmc::HalfBits;
use ok_usbc_pd::codec::decoder::{Decoder, Receive};
use ok_usbc_pd::codec::frame::{Frame, MAX_PAYLOAD, OrderedSet, Packet, Sop};
use std::cell::Cell;

/// Bytes of the long buffer: more than a `Packet` holds.
const LONG_BUFFER: usize = 64;

std::thread_local! {
    /// The long buffer, leaked once and lent to each run's decoder.
    static LONG: Cell<Option<&'static mut [u8]>> =
        Cell::new(Some(Box::leak(vec![0; LONG_BUFFER].into_boxed_slice())));
}

/// One damage to the intervals of a frame, as `damage` applies it. `at` counts
/// intervals; it is reduced modulo the number of intervals minus 1.
#[derive(Arbitrary, Debug)]
enum Damage {
    /// Splits the interval `at` in two at `split` and puts an interval of `len`
    /// ticks (at least 1) between the halves: a glitch.
    Glitch { at: u16, split: u16, len: u8 },
    /// Joins the interval `at` with the next one, capped at 0x7FFF ticks: a
    /// lost edge.
    Merge { at: u16 },
    /// Cuts the capture off after `at` intervals, keeping at least one.
    Truncate { at: u16 },
    /// Sets the interval `at` to `ticks`, masked to 0x7FFF.
    Set { at: u16, ticks: u16 },
    /// Removes the interval `at`.
    Remove { at: u16 },
    /// Puts these bytes in front of the frame as intervals: garbage before the
    /// preamble.
    Prefix(Vec<u8>),
}

/// What one run does: the frame to send, the line model it goes through and the
/// damage on top.
#[derive(Arbitrary, Debug)]
struct Input {
    /// Selects the ordered set: an index into `OrderedSet::ALL`, taken modulo
    /// its length.
    set: u8,
    /// The number of data objects of the packet, taken modulo 8.
    objects: u8,
    /// The bytes of the payload. The header's Number of Data Objects (byte 1,
    /// bits 6..4) is set from `objects`, and the first 2 + 4 x `objects` bytes
    /// are used.
    payload: [u8; MAX_PAYLOAD],
    /// Where the bit rate lies between `MIN_BIT_RATE` and `MAX_BIT_RATE`, in
    /// 1/255ths.
    bit_rate: u8,
    /// The skew of the edges: the value / 128 of `EDGE_SLACK_UI`, added to the
    /// even edges and taken from the odd ones.
    skew: i8,
    /// The jitter of each edge, repeated over the edges: each value / 128 of
    /// the slack that `skew` leaves. An empty list means no jitter.
    jitter: Vec<i8>,
    /// How many intervals the decoder gets in one call, at least 1.
    chunk: u8,
    /// The damages to apply; only the first 4 are used.
    damage: Vec<Damage>,
}

/// Builds the frame that is sent: the ordered set `input.set` picks, and for a
/// SOP* a packet of `input.objects` data objects.
fn frame(input: &Input) -> Frame {
    match OrderedSet::ALL[usize::from(input.set) % OrderedSet::ALL.len()] {
        OrderedSet::Sop(sop) => {
            let objects = input.objects % 8;
            let mut payload = input.payload;
            payload[1] = (payload[1] & 0x8F) | (objects << 4);
            let len = 2 + 4 * usize::from(objects);
            Frame::Packet(Packet::new(sop, &payload[..len]).unwrap())
        }
        OrderedSet::Reset(reset) => Frame::Reset(reset),
    }
}

/// Applies the damage and says whether it may have touched the preamble or
/// the ordered set: the first `region` intervals, or all of them after
/// garbage went in front.
fn damage(intervals: &mut Vec<u32>, damage: &Damage, region: usize) -> bool {
    let len = intervals.len();
    if len < 2 {
        return false;
    }
    let touches = |i: usize| i < region;
    let at = |at: u16| usize::from(at) % (len - 1);
    match *damage {
        Damage::Glitch {
            at: i,
            split,
            len: glitch,
        } => {
            let i = at(i);
            let d = intervals[i].max(2);
            let split = 1 + u32::from(split) % (d - 1);
            intervals.splice(i..=i, [split, u32::from(glitch).max(1), d - split]);
            touches(i)
        }
        Damage::Merge { at: i } => {
            let i = at(i);
            let merged = (intervals[i] + intervals[i + 1]).min(0x7FFF);
            intervals.splice(i..=i + 1, [merged]);
            touches(i)
        }
        Damage::Truncate { at: i } => {
            intervals.truncate(at(i).max(1));
            false
        }
        Damage::Set { at: i, ticks } => {
            intervals[at(i)] = u32::from(ticks) & 0x7FFF;
            touches(at(i))
        }
        Damage::Remove { at: i } => {
            intervals.remove(at(i));
            touches(at(i))
        }
        Damage::Prefix(ref garbage) => {
            intervals.splice(0..0, garbage.iter().map(|&d| u32::from(d)));
            !garbage.is_empty()
        }
    }
}

fuzz_target!(|input: Input| {
    let sent = frame(&input);
    let span = support::MAX_BIT_RATE - support::MIN_BIT_RATE;
    let bit_rate = support::MIN_BIT_RATE + span * f64::from(input.bit_rate) / 255.0;
    let skew = support::EDGE_SLACK_UI * f64::from(input.skew) / 128.0;
    let jitter = support::EDGE_SLACK_UI - skew.abs();
    let half_bits = HalfBits::from(&sent);
    let mut intervals = support::intervals(&half_bits, support::ui_ticks(bit_rate), |k| {
        let edge_skew = if k % 2 == 0 { skew } else { -skew };
        let edge_jitter = match input.jitter.len() {
            0 => 0.0,
            n => jitter * f64::from(input.jitter[k % n]) / 128.0,
        };
        edge_skew + edge_jitter
    });
    // Edges up to the end of the ordered set, and room for the 2 intervals
    // each earlier glitch can put in front.
    let ordered_set_end = 2 * (64 + 20);
    let edges = support::edges(&half_bits);
    let damages = input.damage.len().min(4);
    let region = edges.iter().filter(|&&edge| edge < ordered_set_end).count() + 2 * damages + 1;
    let mut touched = false;
    for each in &input.damage[..damages] {
        touched |= damage(&mut intervals, each, region);
    }

    let chunk = usize::from(input.chunk).max(1);
    let bounds: Vec<(usize, usize)> = (0..intervals.len().max(1))
        .step_by(chunk)
        .map(|from| (from, (from + chunk).min(intervals.len())))
        .collect();
    let all = [
        Sop::Sop,
        Sop::SopPrime,
        Sop::SopDoublePrime,
        Sop::SopPrimeDebug,
        Sop::SopDoublePrimeDebug,
    ];
    let mut decoder = Decoder::new(support::RX_TICK_HZ, Receive::new(&all).with_cable_reset());
    let received = support::decode(&mut decoder, &intervals, &bounds);
    match &received {
        _ if damages == 0 => assert_eq!(received, Ok(sent.clone())),
        Ok(Frame::Reset(_)) if touched => {}
        Ok(received) => assert_eq!(*received, sent),
        Err(_) => {}
    }

    let Some(buffer) = LONG.with(Cell::take) else {
        return;
    };
    let _ = decoder.set_long_buffer(buffer);
    let long = support::decode(&mut decoder, &intervals, &bounds);
    match &long {
        _ if damages == 0 => assert_eq!(long, Ok(sent)),
        Ok(Frame::Reset(_)) if touched => {}
        Ok(Frame::Long { len, .. }) => {
            assert!(*len <= LONG_BUFFER);
            assert_eq!(decoder.long_bytes().len(), *len);
        }
        Ok(received) => assert_eq!(*received, sent),
        Err(_) => {}
    }
    LONG.with(|cell| cell.set(decoder.take_long_buffer()));
});
