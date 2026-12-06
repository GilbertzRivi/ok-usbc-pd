//! Shared by the codec tests and the `decoder_roundtrip` fuzz target: a
//! line model that turns half-bits into the intervals an RMT reports (bit
//! rate, edge shifts, damage) and feeds them to the decoder in chunks.

#![allow(dead_code)]

use ok_usbc_pd::codec::bmc::HalfBits;
use ok_usbc_pd::codec::decoder::{DecodeError, Decoder};
use ok_usbc_pd::codec::frame::Frame;
use ok_usbc_pd::phy::RxChunk;
use rand::RngExt;
use rand::rngs::StdRng;

/// The clock of the intervals, in Hz: 25 ns ticks, as `sim::RX_TICK_HZ`.
pub const RX_TICK_HZ: u32 = 40_000_000;

/// The lowest fBitRate, in bit/s: 270 kbps (Table 5.9).
pub const MIN_BIT_RATE: f64 = 270_000.0;
/// The highest fBitRate, in bit/s: 330 kbps (Table 5.9).
pub const MAX_BIT_RATE: f64 = 330_000.0;

/// How far an edge may lie from its place on either side, in UI: the receive
/// mask of Table 5.8 leaves 0.07 UI (X1Rx; X4Rx-X5Rx for the edge in the
/// middle of a 1).
pub const EDGE_SLACK_UI: f64 = 0.07;

/// An `RxChunk` over a slice of intervals.
pub struct Chunk<'a> {
    /// The intervals, in receive clock ticks.
    pub intervals: &'a [u32],
    /// What `RxChunk::frame_ended` returns.
    pub ended: bool,
    /// What `RxChunk::overrun` returns.
    pub overrun: bool,
}

impl RxChunk for Chunk<'_> {
    type Intervals<'b>
        = core::iter::Copied<core::slice::Iter<'b, u32>>
    where
        Self: 'b;

    fn intervals(&self) -> Self::Intervals<'_> {
        self.intervals.iter().copied()
    }

    fn frame_ended(&self) -> bool {
        self.ended
    }

    fn overrun(&self) -> bool {
        self.overrun
    }
}

/// One UI (unit interval) in receive clock ticks at `bit_rate`.
pub fn ui_ticks(bit_rate: f64) -> f64 {
    f64::from(RX_TICK_HZ) / bit_rate
}

/// Edges of the half-bits as the line shows them, in half-bits from the
/// first one. The line idles high and every frame starts low, so the first
/// edge is at 0; the last one is the release after the frame.
pub fn edges(half_bits: &HalfBits) -> Vec<u32> {
    let mut edges = Vec::new();
    let mut level = true;
    for (i, high) in half_bits.iter().enumerate() {
        if high != level {
            edges.push(i as u32);
            level = high;
        }
    }
    edges.push(half_bits.len() as u32);
    edges
}

/// Builds the intervals the RMT reports for a frame, then the 0 that ends its
/// data.
/// `shift` moves edge k (even: falling, odd: rising) by that many UI.
pub fn intervals(
    half_bits: &HalfBits,
    ui_ticks: f64,
    mut shift: impl FnMut(usize) -> f64,
) -> Vec<u32> {
    let times: Vec<f64> = edges(half_bits)
        .into_iter()
        .enumerate()
        .map(|(k, edge)| (f64::from(edge) / 2.0 + shift(k)) * ui_ticks)
        .collect();
    let mut out: Vec<u32> = times
        .windows(2)
        .map(|pair| (pair[1] - pair[0]).round().clamp(1.0, 32767.0) as u32)
        .collect();
    out.push(0);
    out
}

/// Feeds `intervals` to the decoder in the chunks `bounds` gives; only the
/// last one ends the frame. Panics when the decoder answers before it.
pub fn decode(
    decoder: &mut Decoder,
    intervals: &[u32],
    bounds: &[(usize, usize)],
) -> Result<Frame, DecodeError> {
    let (last, chunks) = bounds.split_last().unwrap();
    for &(from, to) in chunks {
        let chunk = Chunk {
            intervals: &intervals[from..to],
            ended: false,
            overrun: false,
        };
        assert!(decoder.feed(&chunk).is_none());
    }
    let chunk = Chunk {
        intervals: &intervals[last.0..last.1],
        ended: true,
        overrun: false,
    };
    decoder.feed(&chunk).unwrap()
}

/// Feeds `intervals` to the decoder as one chunk that ends the frame.
pub fn decode_whole(decoder: &mut Decoder, intervals: &[u32]) -> Result<Frame, DecodeError> {
    decode(decoder, intervals, &[(0, intervals.len())])
}

/// Damages `intervals` in place, 1 to 3 times, as a line or a PHY can: a
/// glitch inside an interval, two merged, a cut-off end, garbage in front, an
/// interval changed or one lost.
pub fn damage(rng: &mut StdRng, intervals: &mut Vec<u32>) {
    for _ in 0..rng.random_range(1..=3) {
        if intervals.len() < 2 {
            return;
        }
        let at = rng.random_range(0..intervals.len() - 1);
        match rng.random_range(0..6) {
            0 => {
                let d = intervals[at].max(2);
                let glitch = rng.random_range(1..=30);
                let split = rng.random_range(1..d);
                intervals.splice(at..=at, [split, glitch, d - split]);
            }
            1 => {
                let merged = intervals[at] + intervals[at + 1];
                intervals.splice(at..=at + 1, [merged.min(0x7FFF)]);
            }
            2 => intervals.truncate(at.max(1)),
            3 => {
                let garbage: Vec<u32> = (0..rng.random_range(1..20))
                    .map(|_| rng.random_range(1..300))
                    .collect();
                intervals.splice(0..0, garbage);
            }
            4 => intervals[at] = rng.random_range(0..400),
            _ => {
                intervals.remove(at);
            }
        }
    }
}

/// Splits `intervals` into chunks with boundaries anywhere and returns their
/// `(from, to)` ranges; the last chunk ends the frame.
pub fn split(rng: &mut StdRng, intervals: &[u32]) -> Vec<(usize, usize)> {
    let mut bounds = Vec::new();
    let mut at = 0;
    loop {
        let len = match rng.random_range(0..4) {
            0 => 1,
            1 => rng.random_range(1..8),
            2 => rng.random_range(1..96),
            _ => intervals.len() + 1,
        };
        let end = (at + len).min(intervals.len());
        bounds.push((at, end));
        if end == intervals.len() {
            return bounds;
        }
        at = end;
    }
}
