//! Raw access to a running port (feature `raw`), for tests of real devices:
//! injections of any layer, a plan for the next GoodCRCs (`super::plan`), and
//! a tap on every frame received.

use core::cell::Cell;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex as AsyncMutex;
use embassy_sync::signal::Signal;
use embassy_time::Duration;
use embassy_time::Instant;

use super::PortLink;
use super::link::{SendError, Seq, TxRequest};
use super::plan::{GoodCrcAction, GoodCrcCorruption, GoodCrcPlan, MAX_GOOD_CRC_DELAY};
use crate::codec::bmc::{HalfBits, LongHalfBits};
use crate::codec::decoder::DecodeError;
use crate::codec::frame::{CRC_BYTES, Frame, Sop};
use crate::codec::symbol::Symbols;
use crate::message::Message;
use crate::queue::Queue;

/// No plan kind set yet. This and the next five are the kinds of a plan as
/// `RawState::plan_kind` stores them.
const PLAN_NONE: u8 = 0;
/// `GoodCrcAction::Skip`.
const PLAN_SKIP: u8 = 1;
/// `GoodCrcAction::Delay`, with the delay in `RawState::plan_delay_us`.
const PLAN_DELAY: u8 = 2;
/// `GoodCrcCorruption::BadCrc`.
const PLAN_BAD_CRC: u8 = 3;
/// `GoodCrcCorruption::WrongMessageId`.
const PLAN_WRONG_ID: u8 = 4;
/// `GoodCrcCorruption::WrongRevision`.
const PLAN_WRONG_REVISION: u8 = 5;

/// The depth of the channel of tap entries downstream has not taken yet.
const TAPS: usize = 8;

/// Raw access to a port that runs with its engine: `PortLink::raw`.
pub struct RawHandle<'a, M: RawMutex> {
    link: &'a PortLink<M>,
}

impl<M: RawMutex> PortLink<M> {
    /// Raw access to the port this link belongs to.
    pub fn raw(&self) -> RawHandle<'_, M> {
        RawHandle { link: self }
    }
}

impl<M: RawMutex> RawHandle<'_, M> {
    /// Sends one value of a layer (`Injection`: 1 the levels on the line, 2
    /// the 4b5b symbols, 3 a frame, 4 a message) between the engine's
    /// messages. With
    /// `wait_good_crc` the port listens tReceive for a GoodCRC and reports it;
    /// frames heard meanwhile are handled as always.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::Transmit` if the PHY cannot prepare or
    /// send the frame, `NotAttached` if no partner is attached, and `HardReset`
    /// if a Hard Reset came while it waited.
    pub async fn inject(
        &self,
        injection: Injection,
        wait_good_crc: bool,
    ) -> Result<InjectReport, SendError> {
        let raw = &self.link.raw;
        let _one_at_a_time = raw.inject_lock.lock().await;
        raw.inject(
            &self.link.requests,
            Pending::Injection(injection),
            wait_good_crc,
        )
        .await
        .1
    }

    /// Sends a frame longer than `HalfBits` holds, as `inject` does, from
    /// downstream's buffer, which comes back with the result. A PHY without
    /// `CcPhy::prepare_from` fails it with `SendError::Transmit`. Dropping
    /// the future before it returns loses the buffer.
    ///
    /// The buffer is `None` only if the port did not leave it under this
    /// request, which it always does: it leaves the frame there when it
    /// refuses it and puts it back before it answers.
    ///
    /// # Errors
    ///
    /// The result is `Err` as for `inject`.
    pub async fn inject_long(
        &self,
        long: LongHalfBits,
        wait_good_crc: bool,
    ) -> (Result<InjectReport, SendError>, Option<LongHalfBits>) {
        let raw = &self.link.raw;
        let _one_at_a_time = raw.inject_lock.lock().await;
        let (seq, result) = raw
            .inject(&self.link.requests, Pending::Long(long), wait_good_crc)
            .await;
        let long = match raw.take_injection(seq) {
            Some(Pending::Long(long)) => Some(long),
            _ => None,
        };
        (result, long)
    }

    /// Sets the plan for the next GoodCRCs; it replaces any plan still
    /// running.
    pub fn set_good_crc_plan(&self, plan: GoodCrcPlan) {
        self.link.raw.set_plan(plan);
    }

    /// The number of GoodCRCs the plan still has to change.
    pub fn good_crc_plan_left(&self) -> u32 {
        self.link.raw.plan_left()
    }

    /// Starts or stops copying every frame received into the tap. A frame
    /// already running when it starts is tapped from there on.
    pub fn set_tap(&self, on: bool) {
        self.link.raw.tap_on.store(on, Ordering::Relaxed);
    }

    /// The next tapped frame, waiting for one.
    pub async fn next_tap(&self) -> TapEntry {
        self.link.raw.taps.next().await
    }

    /// The next tapped frame if one is queued.
    pub fn try_next_tap(&self) -> Option<TapEntry> {
        self.link.raw.taps.try_next()
    }

    /// Tap entries lost because nobody took them, since the last call.
    /// Call it from one task only: two tasks calling it at once can both get
    /// the same entries.
    pub fn take_dropped_taps(&self) -> u32 {
        self.link.raw.taps.take_dropped()
    }

    /// Hands over `buffer` for the intervals of the next frame tapped; it comes
    /// back in its `TapEntry`. Returns the buffer given before and not used
    /// yet, or `None` if there is none.
    pub fn capture_intervals(&self, buffer: &'static mut [u32]) -> Option<&'static mut [u32]> {
        let unused = self.link.raw.buffer.lock(|cell| cell.replace(Some(buffer)));
        self.link.raw.buffer_waiting.store(true, Ordering::Release);
        unused
    }

    /// Lends `buffer` for packets of any length, up to its size with the CRC:
    /// the port's decoder takes it at the start of the next frame
    /// (`Decoder::set_long_buffer`). A packet that is no valid `Packet`, an
    /// Unchunked Extended Message for one (6.5.1), then comes with the buffer
    /// as a [`LongFrame`] (`receive_long`); valid ones go on as before. A long
    /// packet with a good CRC gets its GoodCRC, by the GoodCRC plan.
    ///
    /// Without a buffer lent (the default) the port takes packets of 30 bytes
    /// at most, as without `raw`. The PHY has to capture frames that long too
    /// (`RxChunk`): about 20 half-bits a byte. Returns the buffer lent before
    /// and not taken yet, or `None` if there is none.
    pub fn lend_long_buffer(&self, buffer: &'static mut [u8]) -> Option<&'static mut [u8]> {
        let unused = self
            .link
            .raw
            .long_buffer
            .lock(|cell| cell.replace(Some(buffer)));
        self.link.raw.long_waiting.store(true, Ordering::Release);
        unused
    }

    /// The next long packet, waiting for one.
    pub async fn receive_long(&self) -> LongFrame {
        self.link.raw.long_frames.receive().await
    }

    /// The next long packet if one came.
    pub fn try_receive_long(&self) -> Option<LongFrame> {
        self.link.raw.long_frames.try_receive().ok()
    }
}

/// What `RawHandle::inject` puts on the line, one value of a layer. It goes
/// out between the engine's messages, after the same holdoff and only on an
/// idle line, once: never retried.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Injection {
    /// Layer 4: the port sets the MessageID and builds the frame.
    Message {
        /// The SOP* to send on. `MessageId::Auto` needs one the port keeps
        /// counters for, else `SendError::UnsupportedSop`.
        sop: Sop,
        /// The message. Its MessageID is replaced by the one `id` gives.
        message: Message,
        /// Where the MessageID comes from.
        id: MessageId,
    },
    /// Layer 3: any CRC (`Packet::with_crc`), any ordered set.
    Frame(Frame),
    /// Layer 2: invalid codes, a missing EOP.
    Symbols(Symbols),
    /// Layer 1: any levels on the line.
    HalfBits(HalfBits),
}

/// Where the MessageID of an injected message comes from.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MessageId {
    /// The port's next MessageID for the SOP*. The counter moves on whether
    /// a GoodCRC comes or not, as for a discarded message.
    Auto,
    /// This one (bits 0-2), the counter untouched: duplicates, gaps.
    Fixed(u8),
}

/// What an injection did.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct InjectReport {
    /// When the PHY released the line after the frame.
    pub released_at: Instant,
    /// The MessageID set on an `Injection::Message`. It is `None` for the other
    /// kinds.
    pub message_id: Option<u8>,
    /// The SOP* and MessageID of the first GoodCRC within tReceive, whatever
    /// its MessageID. It is `None` if no wait was asked for or no GoodCRC came.
    pub good_crc: Option<(Sop, u8)>,
}

/// A frame the port received, as the tap sees it. Frames the port sends
/// are not tapped: the port's log has them.
#[derive(Debug)]
pub struct TapEntry {
    /// When the frame ended, or broke off.
    pub at: Instant,
    /// The decoded frame, or why it was dropped. It is `None` if the line went
    /// quiet within a frame (the PHY's chunk gap). Frames on SOP* the port does
    /// not listen to come as `DecodeError::Ignored`.
    pub frame: Option<Result<Frame, DecodeError>>,
    /// The frame's intervals, when downstream gave a buffer for them
    /// (`RawHandle::capture_intervals`).
    pub intervals: Option<Intervals>,
}

/// The intervals of one frame in ticks of the PHY's receive clock
/// (`CcPhy::RX_TICK_HZ`), in downstream's buffer.
#[derive(Debug)]
pub struct Intervals {
    /// Downstream's buffer (`RawHandle::capture_intervals`).
    buffer: &'static mut [u32],
    /// The intervals in `buffer`.
    len: usize,
    /// The intervals of the frame; more than `len` when the buffer was short.
    total: u32,
}

impl Intervals {
    /// An empty capture into `buffer`.
    pub(crate) fn new(buffer: &'static mut [u32]) -> Self {
        Intervals {
            buffer,
            len: 0,
            total: 0,
        }
    }

    /// The intervals kept in the buffer; at most as many as the buffer holds.
    pub fn captured(&self) -> &[u32] {
        &self.buffer[..self.len]
    }

    /// The intervals of the frame; more than were captured when the buffer
    /// was short.
    pub fn total(&self) -> u32 {
        self.total
    }

    /// The buffer back, for the next capture.
    pub fn into_buffer(self) -> &'static mut [u32] {
        self.buffer
    }

    /// Adds the intervals of a chunk, as many as the buffer has room for; all
    /// of them count in `total`.
    #[inline(always)]
    pub(crate) fn push(&mut self, intervals: impl ExactSizeIterator<Item = u32>) {
        self.total = self.total.saturating_add(intervals.len() as u32);
        for interval in intervals {
            let Some(slot) = self.buffer.get_mut(self.len) else {
                break;
            };
            *slot = interval;
            self.len += 1;
        }
    }
}

/// A packet the port received into downstream's long buffer
/// (`RawHandle::lend_long_buffer`): one that is no `Packet`, longer than 34
/// bytes with the CRC, of a length its header does not give, or with a bad
/// CRC. The buffer comes with it; lend it again for the next one.
#[derive(Debug)]
pub struct LongFrame {
    /// When the port took it, after its GoodCRC if one went out.
    pub at: Instant,
    /// The SOP* sequence it came with.
    pub sop: Sop,
    /// The CRC over the bytes leaves the residual (5.3.1.1.4 item 6). Only
    /// then a GoodCRC went out, by the GoodCRC plan.
    pub crc_ok: bool,
    /// Downstream's buffer, the bytes from the start.
    buffer: &'static mut [u8],
    /// The bytes in `buffer`, the CRC included.
    len: usize,
}

impl LongFrame {
    /// The bytes between the ordered set and the EOP, the CRC included.
    pub fn bytes(&self) -> &[u8] {
        &self.buffer[..self.len]
    }

    /// The bytes without the 4 of the CRC: the header and the rest of the
    /// message. Empty for fewer than 4 bytes.
    pub fn payload(&self) -> &[u8] {
        &self.buffer[..self.len.saturating_sub(CRC_BYTES)]
    }

    /// The buffer back, for the next long packet.
    pub fn into_buffer(self) -> &'static mut [u8] {
        self.buffer
    }
}

/// What waits for the port in `RawState`.
pub(crate) enum Pending {
    /// An injection that fits in `HalfBits`.
    Injection(Injection),
    /// A frame longer than `HalfBits` holds (`RawHandle::inject_long`).
    Long(LongHalfBits),
}

/// The plan in atomics: the port's GoodCRC path reads two counters when no
/// plan is set (and nothing without `raw`). Loads and stores only, one writer
/// per atomic, so cores without atomic read-modify-write work too: downstream
/// writes the plan and numbers it (`plan_number`), the port
/// counts what it used of the plan with that number. The tap costs the
/// receive path one flag per frame while off.
pub(crate) struct RawState<M: RawMutex> {
    /// The kind of the plan: one of the `PLAN_*` values.
    plan_kind: AtomicU8,
    /// The delay of a `PLAN_DELAY` plan, in us.
    plan_delay_us: AtomicU32,
    /// How many GoodCRCs the plan covers (`GoodCrcPlan::count`).
    plan_count: AtomicU32,
    /// Counts the plans set; the port tells a new plan by it.
    plan_number: AtomicU32,
    /// How many GoodCRCs the plan numbered `plan_used_number` has used.
    plan_used: AtomicU32,
    /// The `plan_number` that `plan_used` counts for.
    plan_used_number: AtomicU32,
    /// Whether the tap is on (`RawHandle::set_tap`).
    tap_on: AtomicBool,
    /// The frames tapped, for downstream.
    taps: Queue<M, TapEntry, TAPS>,
    /// A buffer for the intervals of the next frame tapped.
    buffer_waiting: AtomicBool,
    /// Downstream's buffer for those intervals, until the port takes it.
    buffer: Mutex<M, Cell<Option<&'static mut [u32]>>>,
    /// One injection at a time: it waits here, `TxRequest::Inject` tells
    /// the port, the report comes back in `inject_result`.
    inject_lock: AsyncMutex<M, ()>,
    /// The injection of the request in hand, with its number.
    injection: Mutex<M, Cell<Option<(Seq, Pending)>>>,
    /// The report of the last injection, with its number.
    pub(crate) inject_result: Signal<M, (Seq, Result<InjectReport, SendError>)>,
    /// The number of the last injection.
    inject_seq: AtomicU32,
    /// Whether the port answers received messages with a GoodCRC by itself.
    /// Switched by a `RawPort` only; a port with an engine keeps both on.
    pub(crate) auto_good_crc: AtomicBool,
    /// Whether the port detaches by itself when the lines read open.
    pub(crate) auto_detach: AtomicBool,
    /// A long buffer waits in `long_buffer` for the decoder.
    long_waiting: AtomicBool,
    /// Downstream's buffer for long packets, until the port takes it.
    long_buffer: Mutex<M, Cell<Option<&'static mut [u8]>>>,
    /// The long packets received, with their buffer, for downstream.
    long_frames: Channel<M, LongFrame, 1>,
}

impl<M: RawMutex> RawState<M> {
    /// An empty state: no plan, tap off, automatic GoodCRC and detach on.
    pub(crate) const fn new() -> Self {
        RawState {
            plan_kind: AtomicU8::new(PLAN_NONE),
            plan_delay_us: AtomicU32::new(0),
            plan_count: AtomicU32::new(0),
            plan_number: AtomicU32::new(0),
            plan_used: AtomicU32::new(0),
            plan_used_number: AtomicU32::new(0),
            tap_on: AtomicBool::new(false),
            taps: Queue::new(),
            buffer_waiting: AtomicBool::new(false),
            buffer: Mutex::new(Cell::new(None)),
            inject_lock: AsyncMutex::new(()),
            injection: Mutex::new(Cell::new(None)),
            inject_result: Signal::new(),
            inject_seq: AtomicU32::new(0),
            auto_good_crc: AtomicBool::new(true),
            auto_detach: AtomicBool::new(true),
            long_waiting: AtomicBool::new(false),
            long_buffer: Mutex::new(Cell::new(None)),
            long_frames: Channel::new(),
        }
    }

    /// Whether downstream lent a long buffer the port has not taken yet. One
    /// load: the port asks at the start of every frame.
    #[inline(always)]
    pub(crate) fn long_waiting(&self) -> bool {
        self.long_waiting.load(Ordering::Acquire)
    }

    /// The long buffer downstream lent. Returns `None` if there is none.
    pub(crate) fn take_long_buffer(&self) -> Option<&'static mut [u8]> {
        self.long_waiting.store(false, Ordering::Relaxed);
        self.long_buffer.lock(Cell::take)
    }

    /// Hands a long packet to downstream. Returns its buffer if the one
    /// before it was not taken yet.
    pub(crate) fn deliver_long(
        &self,
        sop: Sop,
        crc_ok: bool,
        buffer: &'static mut [u8],
        len: usize,
    ) -> Option<&'static mut [u8]> {
        let len = len.min(buffer.len());
        let frame = LongFrame {
            at: Instant::now(),
            sop,
            crc_ok,
            buffer,
            len,
        };
        self.long_frames
            .try_send(frame)
            .err()
            .map(|error| match error {
                embassy_sync::channel::TrySendError::Full(frame) => frame.buffer,
            })
    }

    /// Whether the port answers received messages with a GoodCRC by itself.
    #[inline(always)]
    pub(crate) fn auto_good_crc(&self) -> bool {
        self.auto_good_crc.load(Ordering::Relaxed)
    }

    /// Whether the port detaches by itself.
    pub(crate) fn auto_detach(&self) -> bool {
        self.auto_detach.load(Ordering::Relaxed)
    }

    /// The injection of request `seq`. Returns `None` if there is none, or if
    /// it is one of another request, which stays for that request.
    pub(crate) fn take_injection(&self, seq: Seq) -> Option<Pending> {
        self.injection.lock(|cell| match cell.take() {
            Some((from, pending)) if from == seq => Some(pending),
            other => {
                cell.set(other);
                None
            }
        })
    }

    /// Puts a long frame back, for `RawHandle::inject_long` to return.
    pub(crate) fn put_back(&self, seq: Seq, long: LongHalfBits) {
        self.injection
            .lock(|cell| cell.set(Some((seq, Pending::Long(long)))));
    }

    /// Sends an injection to the port and waits for its report. It runs under
    /// `inject_lock`, so `inject_seq` has one writer.
    async fn inject(
        &self,
        requests: &Channel<M, (Seq, TxRequest), 1>,
        pending: Pending,
        wait_good_crc: bool,
    ) -> (Seq, Result<InjectReport, SendError>) {
        let seq = self.inject_seq.load(Ordering::Relaxed).wrapping_add(1);
        self.inject_seq.store(seq, Ordering::Relaxed);
        self.injection.lock(|cell| cell.set(Some((seq, pending))));
        requests
            .send((seq, TxRequest::Inject { wait_good_crc }))
            .await;
        loop {
            let (from, result) = self.inject_result.wait().await;
            if from == seq {
                return (seq, result);
            }
        }
    }

    /// Whether the tap is on.
    #[inline(always)]
    pub(crate) fn tap_on(&self) -> bool {
        self.tap_on.load(Ordering::Relaxed)
    }

    /// Takes the buffer downstream gave for the intervals of the next frame
    /// tapped. Returns `None` if none waits.
    pub(crate) fn take_buffer(&self) -> Option<&'static mut [u32]> {
        if !self.buffer_waiting.load(Ordering::Acquire) {
            return None;
        }
        self.buffer_waiting.store(false, Ordering::Relaxed);
        self.buffer.lock(Cell::take)
    }

    /// Queues a tap entry, or counts it as dropped if the queue is full.
    pub(crate) fn tap(&self, entry: TapEntry) {
        self.taps.push(entry);
    }

    /// Sets a plan, downstream's side. It replaces the plan before it, and a
    /// delay is cut to `MAX_GOOD_CRC_DELAY`.
    pub(crate) fn set_plan(&self, plan: GoodCrcPlan) {
        let kind = match plan.action {
            GoodCrcAction::Skip => PLAN_SKIP,
            GoodCrcAction::Delay(delay) => {
                let delay = delay.min(MAX_GOOD_CRC_DELAY).as_micros() as u32;
                self.plan_delay_us.store(delay, Ordering::Relaxed);
                PLAN_DELAY
            }
            GoodCrcAction::Corrupt(GoodCrcCorruption::BadCrc) => PLAN_BAD_CRC,
            GoodCrcAction::Corrupt(GoodCrcCorruption::WrongMessageId) => PLAN_WRONG_ID,
            GoodCrcAction::Corrupt(GoodCrcCorruption::WrongRevision) => PLAN_WRONG_REVISION,
        };
        self.plan_kind.store(kind, Ordering::Relaxed);
        self.plan_count.store(plan.count, Ordering::Relaxed);
        let number = self.plan_number.load(Ordering::Relaxed);
        self.plan_number
            .store(number.wrapping_add(1), Ordering::Release);
    }

    /// The number of GoodCRCs the plan still has to change.
    pub(crate) fn plan_left(&self) -> u32 {
        let number = self.plan_number.load(Ordering::Acquire);
        let count = self.plan_count.load(Ordering::Relaxed);
        if self.plan_used_number.load(Ordering::Relaxed) != number {
            return count;
        }
        count.saturating_sub(self.plan_used.load(Ordering::Relaxed))
    }

    /// Whether the GoodCRC is not the plain one: a plan with some left, or
    /// automatic GoodCRC off. Plain loads, the GoodCRC path asks every time.
    #[inline(always)]
    pub(crate) fn good_crc_changed(&self) -> bool {
        self.plan_left() != 0 || !self.auto_good_crc()
    }

    /// Takes the action for this GoodCRC and counts it as used, the port's
    /// side. Returns `None` if the plan has none left.
    pub(crate) fn take_action(&self) -> Option<GoodCrcAction> {
        let number = self.plan_number.load(Ordering::Acquire);
        if self.plan_used_number.load(Ordering::Relaxed) != number {
            self.plan_used.store(0, Ordering::Relaxed);
            self.plan_used_number.store(number, Ordering::Relaxed);
        }
        let used = self.plan_used.load(Ordering::Relaxed);
        if used >= self.plan_count.load(Ordering::Relaxed) {
            return None;
        }
        self.plan_used.store(used + 1, Ordering::Relaxed);
        match self.plan_kind.load(Ordering::Relaxed) {
            PLAN_SKIP => Some(GoodCrcAction::Skip),
            PLAN_DELAY => Some(GoodCrcAction::Delay(Duration::from_micros(u64::from(
                self.plan_delay_us.load(Ordering::Relaxed),
            )))),
            PLAN_BAD_CRC => Some(GoodCrcAction::Corrupt(GoodCrcCorruption::BadCrc)),
            PLAN_WRONG_ID => Some(GoodCrcAction::Corrupt(GoodCrcCorruption::WrongMessageId)),
            PLAN_WRONG_REVISION => Some(GoodCrcAction::Corrupt(GoodCrcCorruption::WrongRevision)),
            _ => None,
        }
    }
}
