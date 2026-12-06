//! The port's decoder, and with `raw` the tap on what goes through it.

use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_time::Instant;

use super::PortLink;
#[cfg(feature = "raw")]
use super::raw::{Intervals, TapEntry};
use crate::codec::decoder::{DecodeError, Decoder};
use crate::codec::frame::Frame;
use crate::phy::RxChunk;

/// The port's receive side: the decoder, and with `raw` the tap of the
/// frame in progress.
pub(super) struct Receiver {
    /// Turns the PHY's chunks into frames.
    decoder: Decoder,
    /// When the last frame ended on the line, as the PHY stamped it
    /// (`RxChunk::frame_end`).
    frame_end: Option<Instant>,
    /// It is `Some` while a frame is tapped, with its intervals when
    /// downstream gave a buffer.
    #[cfg(feature = "raw")]
    tapped: Option<Option<Intervals>>,
}

impl Receiver {
    /// A receiver with no frame tapped.
    pub(super) fn new(decoder: Decoder) -> Self {
        Receiver {
            decoder,
            frame_end: None,
            #[cfg(feature = "raw")]
            tapped: None,
        }
    }

    /// Feeds `chunk` to the decoder, taps it while the tap is on, and
    /// returns the frame when the chunk ends it (`Decoder::feed`).
    #[inline(always)]
    pub(super) fn feed<C: RxChunk, M: RawMutex>(
        &mut self,
        chunk: &C,
        link: &PortLink<M>,
    ) -> Option<Result<Frame, DecodeError>> {
        #[cfg(feature = "raw")]
        if self.tapped.is_some() || link.raw.tap_on() {
            self.tap_chunk(chunk, link);
        }
        #[cfg(feature = "raw")]
        if link.raw.long_waiting() && self.decoder.at_frame_start() {
            self.take_long_buffer_lent(link);
        }
        #[cfg(not(feature = "raw"))]
        let _ = link;
        let frame = self.decoder.feed(chunk);
        if frame.is_some() {
            self.frame_end = chunk.frame_end();
        }
        #[cfg(feature = "raw")]
        if let Some(frame) = &frame
            && self.tapped.is_some()
        {
            self.tap_frame(frame, link);
        }
        frame
    }

    /// Queues the tapped frame with its intervals, off the receive path.
    #[cfg(feature = "raw")]
    #[inline(never)]
    fn tap_frame<M: RawMutex>(&mut self, frame: &Result<Frame, DecodeError>, link: &PortLink<M>) {
        if let Some(intervals) = self.tapped.take() {
            link.raw.tap(TapEntry {
                at: Instant::now(),
                frame: Some(frame.clone()),
                intervals,
            });
        }
    }

    /// Gives the decoder the long buffer downstream lent, off the receive
    /// path. One lent while the decoder still has one replaces it, and the
    /// old one is dropped: downstream keeps only one in flight.
    #[cfg(feature = "raw")]
    #[inline(never)]
    fn take_long_buffer_lent<M: RawMutex>(&mut self, link: &PortLink<M>) {
        if let Some(buffer) = link.raw.take_long_buffer() {
            let _ = self.decoder.set_long_buffer(buffer);
        }
    }

    /// When the last frame ended on the line. It is `None` if the PHY does
    /// not stamp frames.
    #[inline(always)]
    pub(super) fn frame_end(&self) -> Option<Instant> {
        self.frame_end
    }

    /// The bytes of the last long packet (`Decoder::long_bytes`).
    #[cfg(feature = "raw")]
    pub(super) fn long_bytes(&self) -> &[u8] {
        self.decoder.long_bytes()
    }

    /// Takes the long buffer out of the decoder (`Decoder::take_long_buffer`).
    #[cfg(feature = "raw")]
    pub(super) fn take_long_buffer(&mut self) -> Option<&'static mut [u8]> {
        self.decoder.take_long_buffer()
    }

    /// Gives the decoder a long buffer back (`Decoder::set_long_buffer`).
    #[cfg(feature = "raw")]
    pub(super) fn set_long_buffer(&mut self, buffer: &'static mut [u8]) {
        let _ = self.decoder.set_long_buffer(buffer);
    }

    /// Drops a frame that broke off; a tapped one is queued with no frame.
    pub(super) fn reset<M: RawMutex>(&mut self, link: &PortLink<M>) {
        self.decoder.reset();
        #[cfg(feature = "raw")]
        if let Some(intervals) = self.tapped.take() {
            link.raw.tap(TapEntry {
                at: Instant::now(),
                frame: None,
                intervals,
            });
        }
        #[cfg(not(feature = "raw"))]
        let _ = link;
    }

    /// Keeps the intervals of `chunk` for the tap, off the receive path:
    /// only while the tap is on.
    #[cfg(feature = "raw")]
    #[inline(never)]
    fn tap_chunk<C: RxChunk, M: RawMutex>(&mut self, chunk: &C, link: &PortLink<M>) {
        if self.tapped.is_none() {
            self.tapped = Some(link.raw.take_buffer().map(Intervals::new));
        }
        if let Some(Some(intervals)) = &mut self.tapped {
            intervals.push(chunk.intervals());
        }
    }
}
