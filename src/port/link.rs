//! The channels between the port task, the policy engine and downstream
//! (`PortLink`), and the engine's side of them (`PortHandle`) with the events,
//! requests, errors and values that go through. `SinkRole` and the methods of
//! `PortHandle` for a sink port (`vbus`, `vbus_level`,
//! `set_collision_avoidance`) need feature `sink`.

use core::marker::PhantomData;
#[cfg(feature = "sink")]
use core::sync::atomic::AtomicU8;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::channel::{Channel, TrySendError};
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, with_timeout};

use super::log::{MessageLog, PortLog};
use crate::codec::frame::Sop;
use crate::heartbeat::Heartbeat;
use crate::message::Message;
use crate::message::extended::Chunks;
use crate::message::header::{ExtendedType, Sender, SpecRevision};
use crate::phy::CcLine;
use crate::queue::Queue;
use crate::units::{Milliamps, Millivolts};

/// How long the sender of a chunked message waits for the partner's request
/// for the next chunk: the 30 ms maximum of tChunkSenderRequest (24-30 ms,
/// Table 7.9).
const CHUNK_SENDER_REQUEST: Duration = Duration::from_millis(30);
/// How long to wait for a chunk asked for: the 30 ms maximum of
/// tChunkSenderResponse (24-30 ms, Table 7.9).
const CHUNK_SENDER_RESPONSE: Duration = Duration::from_millis(30);

/// The depth of the channel of events the engine has not taken yet.
const EVENTS: usize = 8;
/// The depth of the channel of log entries downstream has not drained yet. An
/// attach with cable discovery, caps, contract and the first queries logs ~30
/// entries within ~300 ms, while a log task that also drives a display can be
/// away that long, and a PPS phone's bursts of Requests log more.
const LOGS: usize = 128;

/// The value of `PortLink::vbus` while the port has read no VBUS.
pub(crate) const NO_VBUS: u32 = u32::MAX;
/// No VBUS level read yet. This and the next three are `VbusLevel` as the
/// values of `PortLink::vbus_level`, an atomic, for a sink port.
#[cfg(feature = "sink")]
pub(crate) const LEVEL_NONE: u8 = 0;
/// `VbusLevel::Off`.
#[cfg(feature = "sink")]
pub(crate) const LEVEL_OFF: u8 = 1;
/// `VbusLevel::Between`.
#[cfg(feature = "sink")]
pub(crate) const LEVEL_BETWEEN: u8 = 2;
/// `VbusLevel::Present`.
#[cfg(feature = "sink")]
pub(crate) const LEVEL_PRESENT: u8 = 3;

/// Every request carries a number and its result carries it back: a caller
/// that gave up on a request (dropped its future) leaves the request to run,
/// and its result goes to nobody instead of to the next caller. The engine's
/// requests and the raw injections count apart, each with one writer.
pub(crate) type Seq = u32;

/// The channels between the port, the engine and downstream. Downstream
/// owns it (usually a static) and picks the lock; the crate has no statics.
/// Logs from another core than the port's: `try_next_log` on a timer, not
/// `next_log` (see `SourceLink`).
pub struct PortLink<M: RawMutex> {
    /// What the port tells the engine.
    pub(crate) events: Channel<M, PortEvent, EVENTS>,
    /// The engine's request in hand, with its number: one at a time.
    pub(crate) requests: Channel<M, (Seq, TxRequest), 1>,
    /// The result of the last request, with the number of that request.
    pub(crate) results: Signal<M, (Seq, Result<(), SendError>)>,
    /// The number of the last request sent.
    request_seq: AtomicU32,
    /// What the port did, for downstream to drain.
    logs: Queue<M, PortLog, LOGS>,
    /// Whether a partner is attached: from the Attached event to the Detached
    /// one.
    pub(crate) attached: AtomicBool,
    /// A sink in an Explicit Contract at PD 3.x: Rp is collision avoidance.
    pub(crate) collision_avoidance: AtomicBool,
    /// The port's board can supply VCONN (`Vconn::can_supply`).
    pub(crate) vconn_capable: AtomicBool,
    /// VBUS in mV as a sink port last read it; `NO_VBUS` without a reading.
    pub(crate) vbus: AtomicU32,
    /// `VbusLevel` as one of the `LEVEL_*` values.
    #[cfg(feature = "sink")]
    pub(crate) vbus_level: AtomicU8,
    /// Bumped by the port loop (`beat`).
    pub(crate) heartbeat: Heartbeat,
    /// The state of the raw hooks.
    #[cfg(feature = "raw")]
    pub(crate) raw: super::raw::RawState<M>,
}

impl<M: RawMutex> PortLink<M> {
    /// An empty link: nothing queued, not attached.
    pub const fn new() -> Self {
        PortLink {
            events: Channel::new(),
            requests: Channel::new(),
            results: Signal::new(),
            request_seq: AtomicU32::new(0),
            logs: Queue::new(),
            attached: AtomicBool::new(false),
            collision_avoidance: AtomicBool::new(false),
            vconn_capable: AtomicBool::new(false),
            vbus: AtomicU32::new(NO_VBUS),
            #[cfg(feature = "sink")]
            vbus_level: AtomicU8::new(LEVEL_NONE),
            heartbeat: Heartbeat::new(),
            #[cfg(feature = "raw")]
            raw: super::raw::RawState::new(),
        }
    }

    /// Sends a request to the port and waits for its result; one at a time
    /// (`&mut` handles). The port takes requests one after the other, so the
    /// results of earlier ones all come before this one's.
    pub(crate) async fn request(&self, request: TxRequest) -> Result<(), SendError> {
        let seq = self.request_seq.load(Ordering::Relaxed).wrapping_add(1);
        self.request_seq.store(seq, Ordering::Relaxed);
        self.requests.send((seq, request)).await;
        loop {
            let (from, result) = self.results.wait().await;
            if from == seq {
                return result;
            }
        }
    }

    /// VBUS as a sink port read it last (`PortHandle::vbus`), for downstream
    /// next to the engine: a load switch that checks VBUS before it closes.
    /// Returns `None` if the port has read none: a source port, or a board that
    /// cannot read VBUS.
    pub fn vbus(&self) -> Option<Millivolts> {
        match self.vbus.load(Ordering::Relaxed) {
            NO_VBUS => None,
            mv => Some(Millivolts(mv)),
        }
    }

    /// Counts up while the port loop runs, for the supervisor's watchdog
    /// (`power::Watched`). The port beats once per `attach_poll` (plus
    /// `attach_debounce` while a partner shows up) while it waits for an
    /// attach, at least once per `detach_poll` in a session, and every 50 ms
    /// in Error Recovery. A `max_age` of a few times the longest of these
    /// leaves room: 1 s for the timing of `sim::PORT_CONFIG`.
    pub fn heartbeat(&self) -> &Heartbeat {
        &self.heartbeat
    }

    /// Bumps the heartbeat of the port loop.
    pub(crate) fn beat(&self) {
        self.heartbeat.beat();
    }

    /// Queues `event` even if the queue is full. Attach, detach and Hard Reset
    /// must reach the engine: when the queue is full the oldest message makes
    /// room, it belongs to a session or a contract that is over.
    pub(crate) fn force_event(&self, event: PortEvent) {
        let mut event = event;
        loop {
            match self.events.try_send(event) {
                Ok(()) => return,
                Err(TrySendError::Full(back)) => event = back,
            }
            if self.events.try_receive().is_ok() {
                self.log(PortLog::EngineInboxFull);
            }
        }
    }

    /// Queues `entry` for downstream, or counts it as dropped if the queue is
    /// full.
    pub(crate) fn log(&self, entry: PortLog) {
        self.logs.push(entry);
    }

    /// The next log entry, waiting for one.
    pub async fn next_log(&self) -> PortLog {
        self.logs.next().await
    }

    /// The next log entry if there is one.
    pub fn try_next_log(&self) -> Option<PortLog> {
        self.logs.try_next()
    }

    /// Log entries lost because nobody drained them, since the last call.
    /// Call it from one task only: two tasks calling it at once can both get
    /// the same entries.
    pub fn take_dropped_logs(&self) -> u32 {
        self.logs.take_dropped()
    }
}

impl<M: RawMutex> Default for PortLink<M> {
    fn default() -> Self {
        Self::new()
    }
}

/// The role of the port a handle belongs to, in its type: a sink engine on a
/// source port's handle does not compile.
#[cfg(feature = "source")]
#[derive(Clone, Copy, Debug)]
pub struct SourceRole;
/// The role of a sink port's handle; see `SourceRole`.
#[cfg(feature = "sink")]
#[derive(Clone, Copy, Debug)]
pub struct SinkRole;

/// The engine's side of the port: `Port::new_source` or `Port::new_sink`
/// hands it out with the port, and it goes to `Source::new` or `Sink::new`
/// (or `RawPort` with feature `raw`). `R` is the role, `SourceRole` or
/// `SinkRole`: the calls of one role only exist on its handle.
pub struct PortHandle<'a, M: RawMutex, R> {
    /// The channels to the port.
    link: &'a PortLink<M>,
    /// An attach that `drain_messages` took out of the queue, for
    /// `wait_attach`.
    stashed_attach: Option<Attachment>,
    /// The role of the port, in the type only (`SourceRole`, `SinkRole`).
    role: PhantomData<R>,
}

#[cfg(feature = "source")]
impl<M: RawMutex> PortHandle<'_, M, SourceRole> {
    /// Cable Reset Signaling (7.1.4), the DFP's last resort with a cable plug
    /// whose Soft Reset failed: the SOP' and SOP'' counters start over. Only a
    /// source port (the DFP and VCONN source) sends it.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::Transmit` if the PHY could not send it,
    /// `NotAttached` if no partner is attached, or `HardReset` if a Hard Reset
    /// came while the request waited.
    pub async fn cable_reset(&mut self) -> Result<(), SendError> {
        self.request(TxRequest::CableReset).await
    }
}

#[cfg(feature = "sink")]
impl<M: RawMutex> PortHandle<'_, M, SinkRole> {
    /// VBUS as the port read it last, at most a detach poll ago. Returns `None`
    /// on a board that cannot read it.
    pub fn vbus(&self) -> Option<Millivolts> {
        self.link.vbus()
    }

    /// VBUS against the sink thresholds as the port read it last. Returns
    /// `None` until it has read VBUS, with no thresholds configured, or on a
    /// board that cannot read it.
    pub fn vbus_level(&self) -> Option<VbusLevel> {
        match self.link.vbus_level.load(Ordering::Relaxed) {
            LEVEL_OFF => Some(VbusLevel::Off),
            LEVEL_BETWEEN => Some(VbusLevel::Between),
            LEVEL_PRESENT => Some(VbusLevel::Present),
            _ => None,
        }
    }

    /// Tells the port whether the AMS starts of this sink wait for SinkTxOK:
    /// the engine says so in an Explicit Contract at PD 3.x. Before one, Rp is
    /// the USB Type-C current and "Shall not be used for Collision Avoidance"
    /// (5.2.2); PD 2.0 has none. The port clears it at a detach and a Hard
    /// Reset.
    pub fn set_collision_avoidance(&self, on: bool) {
        self.link.collision_avoidance.store(on, Ordering::Relaxed);
    }
}

impl<'a, M: RawMutex, R> PortHandle<'a, M, R> {
    /// Makes the handle for the port of `link`.
    pub(crate) fn new(link: &'a PortLink<M>) -> Self {
        PortHandle {
            link,
            stashed_attach: None,
            role: PhantomData,
        }
    }

    /// Whether the port's board can supply VCONN (`Vconn::can_supply`): it may
    /// take over VCONN in a VCONN Swap (7.13).
    pub fn can_supply_vconn(&self) -> bool {
        self.link.vconn_capable.load(Ordering::Relaxed)
    }

    /// Whether a partner is attached: from the Attached event to the Detached
    /// one.
    pub fn is_attached(&self) -> bool {
        self.link.attached.load(Ordering::Relaxed)
    }

    /// The next event from the port, waiting for one.
    pub async fn next_event(&mut self) -> PortEvent {
        self.link.events.receive().await
    }

    /// Whether an event from the port is queued. The engine must take it before
    /// it starts an AMS of its own, or it answers the sink's Request while the
    /// sink is still answering our query and both talk at once.
    pub fn event_waiting(&self) -> bool {
        !self.link.events.is_empty()
    }

    /// Waits for an attach and returns it. Other events before it are dropped;
    /// an attach that `drain_messages` set aside comes first.
    pub async fn wait_attach(&mut self) -> Attachment {
        if let Some(attachment) = self.stashed_attach.take() {
            return attachment;
        }
        loop {
            if let PortEvent::Attached(attachment) = self.next_event().await {
                return attachment;
            }
        }
    }

    /// Throws away messages and Hard Resets queued while the engine ran its
    /// own Hard Reset: they belong to the contract that is gone, and a stale
    /// Hard Reset read after the new Source_Capabilities would reset the port
    /// a second time. Returns `false` if the partner left meanwhile.
    pub fn drain_messages(&mut self) -> bool {
        let mut attached = true;
        while let Ok(event) = self.link.events.try_receive() {
            match event {
                PortEvent::Message(..) | PortEvent::HardReset => {}
                PortEvent::Detached => attached = false,
                PortEvent::Attached(attachment) => {
                    self.stashed_attach = Some(attachment);
                    attached = false;
                }
            }
        }
        attached && self.is_attached()
    }

    /// The next message from the port partner. Detach and Hard Reset end the
    /// wait as errors; a late cable message is dropped.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `ReceiveError::Timeout` if nothing came within
    /// `timeout`, `Detached` if the partner left, and `HardReset` if Hard Reset
    /// Signaling arrived.
    pub async fn receive(&mut self, timeout: Duration) -> Result<Message, ReceiveError> {
        self.receive_on(Sop::Sop, timeout).await
    }

    /// The next message on `sop`: SOP for the partner, SOP' or SOP'' for a
    /// cable plug. Messages on the other SOP* that arrive meanwhile are
    /// dropped, so a cable plug is asked only while the partner has nothing to
    /// say, or with `receive_on_or_partner`.
    ///
    /// # Errors
    ///
    /// As for `receive`.
    pub async fn receive_on(
        &mut self,
        sop: Sop,
        timeout: Duration,
    ) -> Result<Message, ReceiveError> {
        let (_, message) = self.receive_where(timeout, |from| from == sop).await?;
        Ok(message)
    }

    /// The next message on `sop` or from the partner on SOP, whichever comes
    /// first, with the SOP* it came on: a cable plug's answer, or the partner's
    /// message that the engine has to handle instead.
    ///
    /// # Errors
    ///
    /// As for `receive`.
    pub async fn receive_on_or_partner(
        &mut self,
        sop: Sop,
        timeout: Duration,
    ) -> Result<(Sop, Message), ReceiveError> {
        self.receive_where(timeout, |from| from == sop || from == Sop::Sop)
            .await
    }

    /// Waits up to `timeout` for the next message on a SOP* that `wanted`
    /// takes; messages on the others are dropped.
    async fn receive_where(
        &mut self,
        timeout: Duration,
        wanted: impl Fn(Sop) -> bool,
    ) -> Result<(Sop, Message), ReceiveError> {
        let deadline = Instant::now() + timeout;
        loop {
            let now = Instant::now();
            if now >= deadline {
                return Err(ReceiveError::Timeout);
            }
            match with_timeout(deadline - now, self.next_event()).await {
                Err(_) => return Err(ReceiveError::Timeout),
                Ok(PortEvent::Message(from, message)) if wanted(from) => {
                    return Ok((from, message));
                }
                Ok(PortEvent::HardReset) => return Err(ReceiveError::HardReset),
                Ok(PortEvent::Detached) => return Err(ReceiveError::Detached),
                Ok(PortEvent::Message(..) | PortEvent::Attached(_)) => {}
            }
        }
    }

    /// Sends `request` to the port and waits for its result.
    async fn request(&mut self, request: TxRequest) -> Result<(), SendError> {
        self.link.request(request).await
    }

    /// Sends `message` on `sop` once it passed the check, as the `step` of its
    /// AMS. Returns `Err` with `SendError::InvalidMessage` and sends nothing if
    /// the message is not valid on `sop`; else the errors of the request.
    async fn send_valid(
        &mut self,
        sop: Sop,
        message: Message,
        step: AmsStep,
    ) -> Result<(), SendError> {
        if !message.is_valid_on(sop) {
            self.link.log(PortLog::InvalidMessage(MessageLog {
                at: Instant::now(),
                sop,
                header: message.header(),
                first_object: message.object(0).unwrap_or(0),
            }));
            return Err(SendError::InvalidMessage);
        }
        let request = match step {
            AmsStep::Start => TxRequest::AmsStart(sop, message),
            AmsStep::Continue => TxRequest::Message(sop, message),
        };
        self.request(request).await
    }

    /// Sends the message and waits until the partner acknowledged it with
    /// GoodCRC (after retries) or it failed. The port sets the MessageID.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::NoGoodCrc` if no GoodCRC came after the
    /// retries, `Discarded` if a message of the partner on SOP came first
    /// (7.3), `Transmit` if the PHY failed, `NotAttached` if no partner is
    /// attached, `HardReset` if a Hard Reset came instead, and
    /// `InvalidMessage`, before anything is sent, if the message is not valid
    /// (`Message::is_valid`).
    pub async fn send(&mut self, message: Message) -> Result<(), SendError> {
        self.send_valid(Sop::Sop, message, AmsStep::Continue).await
    }

    /// The first message of an AMS we start (Source_Capabilities, a query,
    /// Alert, Soft_Reset): on a source Rp goes to SinkTxNG first and the
    /// message leaves tSinkTx later; a sink waits for SinkTxOK. Answers use
    /// `send`.
    ///
    /// # Errors
    ///
    /// As for `send`.
    pub async fn send_first(&mut self, message: Message) -> Result<(), SendError> {
        self.send_valid(Sop::Sop, message, AmsStep::Start).await
    }

    /// [`send`](Self::send) on any SOP*: SOP' and SOP'' reach the cable plugs.
    /// A sink port takes only SOP without the feature `sink-cable`
    /// (`SendError::UnsupportedSop`).
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::NoGoodCrc` if no GoodCRC came after the
    /// retries, `Discarded` if a message of the partner on SOP came first
    /// (7.3), `Transmit` if the PHY failed, `NotAttached` if no partner is
    /// attached, `HardReset` if a Hard Reset came instead, `UnsupportedSop` on
    /// a SOP* the port does not take, and `InvalidMessage`, before anything
    /// is sent, if the message is not valid on `sop` (`Message::is_valid`;
    /// bit 5 of the header is reserved on SOP' and SOP'').
    pub async fn send_on(&mut self, sop: Sop, message: Message) -> Result<(), SendError> {
        self.send_valid(sop, message, AmsStep::Continue).await
    }

    /// [`send_first`](Self::send_first) on any SOP*: a message to a cable plug
    /// is an AMS of its own unless it is part of one already running.
    ///
    /// # Errors
    ///
    /// As for `send_on`.
    pub async fn send_first_on(&mut self, sop: Sop, message: Message) -> Result<(), SendError> {
        self.send_valid(sop, message, AmsStep::Start).await
    }

    /// A data block of up to 260 bytes as a Chunked Extended Message on SOP
    /// (6.5.1, the Chunked Tx state diagram, Figure 9.5): chunk 0, then each
    /// next chunk once the partner asked for it within tChunkSenderRequest
    /// (24-30 ms). Chunk 0 is the `step` of its AMS: `AmsStep::Start` starts
    /// one of ours, as [`send_first`](Self::send_first).
    ///
    /// A message of the partner other than the next chunk request ends the
    /// send and comes back in `ExtendedSent::Interrupted`.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::InvalidMessage`, before anything is
    /// sent, if `data` is no valid data block of `kind` or longer than 260
    /// bytes (`Message::extended_chunk`); `NoChunkRequest` if no chunk request
    /// came in time; the errors of `send` for a chunk that did not go out; and
    /// `HardReset` or `NotAttached` for a Hard Reset or a detach while it
    /// waited for a chunk request.
    pub async fn send_extended(
        &mut self,
        kind: ExtendedType,
        data: &[u8],
        sender: Sender,
        revision: SpecRevision,
        step: AmsStep,
    ) -> Result<ExtendedSent, SendError> {
        let chunks = Message::chunk_count(data.len());
        for number in 0..chunks {
            let Some(chunk) = Message::extended_chunk(kind, sender, revision, data, number as u8)
            else {
                return Err(SendError::InvalidMessage);
            };
            let step = if number == 0 { step } else { AmsStep::Continue };
            self.send_valid(Sop::Sop, chunk, step).await?;
            if number + 1 == chunks {
                break;
            }
            match self.receive(CHUNK_SENDER_REQUEST).await {
                Ok(m) if m.is(kind) && m.requested_chunk() == Some(number as u8 + 1) => {}
                Ok(m) => return Ok(ExtendedSent::Interrupted(m)),
                Err(ReceiveError::Timeout) => return Err(SendError::NoChunkRequest),
                Err(ReceiveError::HardReset) => return Err(SendError::HardReset),
                Err(ReceiveError::Detached) => return Err(SendError::NotAttached),
            }
        }
        Ok(ExtendedSent::Sent)
    }

    /// Fetches the rest of a chunked message whose chunk 0 is `first` (6.5.1,
    /// the Chunked Rx state diagram, Figure 9.4): each next chunk asked for at
    /// once (within tChunkReceiverRequest) and awaited for
    /// tChunkSenderResponse (24-30 ms). A message that is not chunk 0 of a
    /// chunked message is returned as it is, with `None`.
    ///
    /// A message that is not the next chunk ends the fetch and is returned
    /// with `None`: a Request or Soft_Reset in between is not lost. A chunk
    /// request that does not go out ends the fetch too, with what came so
    /// far (`Chunks::is_complete` says whether that is all).
    ///
    /// # Errors
    ///
    /// Returns `Err` with `ReceiveError::Detached` if the partner left and
    /// `HardReset` if Hard Reset Signaling arrived, while it waits or sends,
    /// and `Timeout` if a chunk did not come within tChunkSenderResponse.
    pub async fn fetch_chunks(
        &mut self,
        first: Message,
        sender: Sender,
        revision: SpecRevision,
    ) -> Result<(Message, Option<Chunks>), ReceiveError> {
        let Some(mut chunks) = Chunks::start(&first) else {
            return Ok((first, None));
        };
        while let Some(number) = chunks.wanted() {
            let Some(request) = Message::chunk_request(chunks.kind(), number, sender, revision)
            else {
                break;
            };
            match self.send(request).await {
                Ok(()) => {}
                Err(SendError::HardReset) => return Err(ReceiveError::HardReset),
                Err(SendError::NotAttached) => return Err(ReceiveError::Detached),
                Err(_) => break,
            }
            let chunk = self.receive(CHUNK_SENDER_RESPONSE).await?;
            if chunks.add(&chunk).is_err() {
                return Ok((chunk, None));
            }
        }
        Ok((first, Some(chunks)))
    }

    /// Ends our AMS: Rp goes back to SinkTxOk. The engine calls it whenever it
    /// settles in Ready.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::NotAttached` if no partner is attached,
    /// or `HardReset` if a Hard Reset came while the request waited.
    pub async fn ams_done(&mut self) -> Result<(), SendError> {
        self.request(TxRequest::AmsEnd).await
    }

    /// BIST Carrier Mode for 45 ms (tBISTContMode); returns when the carrier is
    /// over. Both ends then go to the default level (9.2.26.4.1.1), so the
    /// port starts over as after a Hard Reset: MessageIDs from 0, and a sink
    /// port lets VBUS go while the source cycles it.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::Transmit` if the PHY could not send it,
    /// `NotAttached` if no partner is attached, or `HardReset` if a Hard Reset
    /// came while the request waited.
    pub async fn bist_carrier(&mut self) -> Result<(), SendError> {
        self.request(TxRequest::BistCarrier).await
    }

    /// Type-C Error Recovery: the termination open and VCONN off for 240 ms
    /// (tErrorRecovery 25 ms, tVCONNDischarge 240 ms when VCONN was sourced),
    /// then a detach and a new attach. VBUS has to be off before the call.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::NotAttached` if no partner is attached,
    /// or `HardReset` if a Hard Reset came while the request waited.
    pub async fn error_recovery(&mut self) -> Result<(), SendError> {
        self.request(TxRequest::ErrorRecovery).await
    }

    /// Switches VCONN on or off on the line opposite the one PD runs on; the
    /// port turns it off by itself on detach.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::NotAttached` if no partner is attached,
    /// or `HardReset` if a Hard Reset came while the request waited.
    pub async fn set_vconn(&mut self, on: bool) -> Result<(), SendError> {
        self.request(TxRequest::Vconn(on)).await
    }

    /// Restarts MessageID counting on both sides of the link, as a Soft Reset
    /// requires: before sending Soft_Reset, and after receiving one, before the
    /// Accept.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::NotAttached` if no partner is attached,
    /// or `HardReset` if a Hard Reset came while the request waited.
    pub async fn reset_protocol(&mut self) -> Result<(), SendError> {
        self.request(TxRequest::ResetProtocol(Sop::Sop)).await
    }

    /// Restarts MessageID counting for `sop` alone, before a Soft_Reset on SOP'
    /// or SOP'' (6.3.13): only the counters of that SOP* start over.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::NotAttached` if no partner is attached,
    /// or `HardReset` if a Hard Reset came while the request waited.
    pub async fn reset_protocol_on(&mut self, sop: Sop) -> Result<(), SendError> {
        self.request(TxRequest::ResetProtocol(sop)).await
    }

    /// Sends Hard Reset Signaling and returns when it is out. The port's
    /// MessageIDs start over. A sink port then lets VBUS go for up to 2.5 s
    /// without a detach.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::Transmit` if the PHY reports a hardware
    /// error, or `NotAttached` if no partner is attached.
    pub async fn hard_reset(&mut self) -> Result<(), SendError> {
        self.request(TxRequest::HardReset).await
    }
}

/// Where a message stands in its AMS, which decides the collision avoidance
/// of 7.2.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AmsStep {
    /// The first message of an AMS we start: a source puts Rp to SinkTxNG and
    /// waits tSinkTx, a sink waits for SinkTxOK.
    Start,
    /// A response, or a later message of an AMS already running: it goes as
    /// soon as the line is free.
    Continue,
}

/// What the port tells the engine. Messages are already acknowledged with
/// GoodCRC when they get here.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum PortEvent {
    /// A partner attached.
    Attached(Attachment),
    /// The session ended: the partner detached, or Error Recovery ran.
    Detached,
    /// A message from the partner on that SOP*. Retries of one already
    /// delivered are not sent again (a `RawPort` hands them over too).
    Message(Sop, Message),
    /// Hard Reset Signaling arrived. While the port waits for the GoodCRC of
    /// its own message it comes as `SendError::HardReset` instead, without this
    /// event.
    HardReset,
}

/// What the port saw when a partner attached.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Attachment {
    /// The line with the partner's termination (a sink's Rd, a source's Rp);
    /// PD runs on it.
    pub line: CcLine,
    /// Whether the other line shows Ra, a cable with an e-marker, which needs
    /// VCONN. Only a source port looks for it.
    pub ra: bool,
    /// The source's Rp when it attached, for a sink port. It is `None` on a
    /// source port.
    pub rp: Option<RpCurrent>,
}

/// The current a source's Rp advertises (USB Type-C), as a sink reads it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RpCurrent {
    /// Default USB power: 500 mA (USB 2.0) or 900 mA (USB 3.x).
    Default,
    /// Rp for 1.5 A.
    Ma1500,
    /// Rp for 3 A.
    Ma3000,
}

impl RpCurrent {
    /// The current in mA. For `Default` it is USB 2.0's 500 mA, the lower of
    /// the two.
    pub const fn milliamps(self) -> Milliamps {
        match self {
            RpCurrent::Default => Milliamps(500),
            RpCurrent::Ma1500 => Milliamps(1500),
            RpCurrent::Ma3000 => Milliamps(3000),
        }
    }
}

/// VBUS against a sink port's thresholds.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum VbusLevel {
    /// At or under the `safe_0v` threshold: vSafe0V.
    Off,
    /// Above the `safe_0v` threshold and under the `present` one.
    Between,
    /// vSafe5V or more.
    Present,
}

/// Why a request to the port, such as a message to send, did not go through.
///
/// What the engines do after each, for an engine of one's own on
/// `PortHandle`: `NotAttached`, wait for the next attach; `HardReset`, run
/// the partner's Hard Reset; `Discarded`, take the partner's message from the
/// events, as it comes first (7.3); `NoGoodCrc`, `Transmit`, `NoChunkRequest`
/// inside an AMS, a Soft Reset (Protocol Error, 9.2.5); `InvalidMessage`
/// and `UnsupportedSop` are mistakes of the caller.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SendError {
    /// No partner is attached, or it left while the request waited.
    NotAttached,
    /// The PHY failed to send (the port logs the `TxError`). With `raw`, also
    /// an injection the PHY cannot send.
    Transmit,
    /// No GoodCRC for the message after the retries (nRetryCount: 3 for a PD
    /// 2.0 header, 2 for 3.x). Its MessageID is used up all the same.
    NoGoodCrc,
    /// Hard Reset Signaling came instead of the GoodCRC, or while the request
    /// waited: the message is dropped and the engine runs the partner's Hard
    /// Reset.
    HardReset,
    /// A SOP* the port keeps no MessageID counter for (on a sink without
    /// `sink-cable`: anything but SOP).
    UnsupportedSop,
    /// A new message from the partner on SOP came first, before the send or
    /// instead of its GoodCRC: ours is dropped (7.3, 9.1.2.3.5) and the
    /// partner's waits in the events.
    Discarded,
    /// A chunked message went out up to a chunk the partner did not ask the
    /// next one of within tChunkSenderRequest (`PortHandle::send_extended`):
    /// a transmission error of the Chunked Tx state diagram (Figure 9.5).
    NoChunkRequest,
    /// The message does not follow the spec (`Message::is_valid`), or has
    /// bit 5 of its header set for SOP' or SOP'' (Table 6.2). Nothing was
    /// sent. A raw port sends any message (`RawPortHandle::send`).
    InvalidMessage,
}

/// How `PortHandle::send_extended` ended when every chunk it sent got its
/// GoodCRC.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ExtendedSent {
    /// The whole data block went out.
    Sent,
    /// The partner sent this message instead of the next chunk request: the
    /// rest of the block is not sent (6.5.1, the Chunked Tx state diagram,
    /// Figure 9.5), and the message is the caller's to handle.
    Interrupted(Message),
}

/// Why a `PortHandle` receive returned no message.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ReceiveError {
    /// No message from the wanted SOP* within the timeout.
    Timeout,
    /// The partner detached while the call waited.
    Detached,
    /// Hard Reset Signaling arrived while the call waited.
    HardReset,
}

/// What the engine asks the port to do (`PortLink::request`).
#[derive(Clone, PartialEq, Eq, Debug)]
pub(crate) enum TxRequest {
    /// A response, or a later message of an AMS already running: Rp stays.
    Message(Sop, Message),
    /// The first message of an AMS we start: Rp goes to SinkTxNG and the
    /// message waits tSinkTx, so the sink can finish what it already started.
    AmsStart(Sop, Message),
    /// Our AMS is over: Rp back to SinkTxOk.
    AmsEnd,
    /// Hard Reset Signaling; the MessageIDs start over.
    HardReset,
    /// The BIST carrier for 45 ms (tBISTContMode).
    BistCarrier,
    /// Type-C Error Recovery: the termination open and VCONN off for 240 ms
    /// (tErrorRecovery, and tVCONNDischarge when VCONN was sourced), then the
    /// port starts over as after a detach.
    ErrorRecovery,
    /// Soft Reset: the MessageID counter of this SOP* and the stored
    /// MessageID of what came on it go back to their initial values; nothing
    /// is sent.
    ResetProtocol(Sop),
    /// Cable Reset Signaling (7.1.4): the SOP' and SOP'' counters start over.
    #[cfg(feature = "source")]
    CableReset,
    /// VCONN on or off, on the line opposite the one PD runs on.
    Vconn(bool),
    /// `RawPortHandle::set_rp`.
    #[cfg(all(feature = "raw", feature = "source"))]
    Rp(crate::phy::Rp),
    /// `RawHandle::inject`: the injection waits in `RawState`.
    #[cfg(feature = "raw")]
    Inject {
        /// Whether to wait for a GoodCRC after the frame.
        wait_good_crc: bool,
    },
}

error_texts!(SendError {
    SendError::NotAttached => "no partner attached",
    SendError::Transmit => "the PHY failed to send",
    SendError::NoGoodCrc => "no GoodCRC after the retries",
    SendError::HardReset => "Hard Reset Signaling came instead",
    SendError::UnsupportedSop => "a SOP* the port does not take",
    SendError::Discarded => "a message of the partner came first",
    SendError::NoChunkRequest => "the partner did not ask for the next chunk",
    SendError::InvalidMessage => "the message does not follow the spec",
});

error_texts!(ReceiveError {
    ReceiveError::Timeout => "no message in time",
    ReceiveError::Detached => "the partner detached",
    ReceiveError::HardReset => "Hard Reset Signaling arrived",
});
