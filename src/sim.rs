//! A virtual cable between two ports, for host tests and fuzzing: the CC
//! wire carries edges in time, the terminations set the CC voltages. Time is
//! whatever embassy-time driver the test links in. `PORT_CONFIG` needs
//! feature `source`, `SINK_PORT_CONFIG` feature `sink`.

use core::cell::RefCell;
use core::future::poll_fn;
use core::task::Poll;

use embassy_futures::select::select;
use embassy_sync::waitqueue::WakerRegistration;
use embassy_time::{Duration, Instant, Timer};
use heapless::{Deque, Vec};

#[cfg(not(feature = "raw"))]
use crate::codec::bmc::MAX_HALF_BITS;
use crate::codec::bmc::{HalfBits, WORD_BITS};
use crate::phy::{
    CcLine, CcPhy, CcSense, CcTermination, Rp, RxChunk, RxError, Termination, TxError, TxReport,
    Vconn,
};
#[cfg(feature = "source")]
use crate::port::{CcThresholds, SourcePortConfig};
#[cfg(feature = "sink")]
use crate::port::{RpThresholds, SinkPortConfig, VbusThresholds};
use crate::units::Millivolts;

/// The capture clock of the virtual PHY, 40 MHz: ticks of 25 ns
/// (`CcPhy::RX_TICK_HZ`).
pub const RX_TICK_HZ: u32 = 40_000_000;
/// Ticks of one UI: 133 of 25 ns are 3.325 us, about 300 kbit/s on the line
/// (tUnitInterval is 3.03 to 3.70 us, 5.5.1, Table 5.9).
const UI_TICKS: u32 = 133;
/// One tick of `RX_TICK_HZ` in ns.
const TICK_NS: u64 = 1_000_000_000 / RX_TICK_HZ as u64;
/// One half-bit in ns: a UI of 133 ticks of 25 ns is 3325 ns, and half of it,
/// rounded down, is 1662.
const HALF_BIT_NS: u64 = UI_TICKS as u64 * TICK_NS / 2;
/// The PHY sees the end of a frame this long after its last edge.
const IDLE_END: Duration = Duration::from_micros(6);
/// Intervals per chunk: a capture unit that hands over 24 codes of two
/// intervals each.
const CHUNK: usize = 48;
/// tInterFrameGap (Table 5.10): a frame starts at least this long after the
/// end of the last one on the wire, whoever sent it.
const INTER_FRAME_GAP: Duration = Duration::from_micros(25);
/// The size of `State::frames`: the frames on the wire the receivers may still
/// be reading.
const IN_FLIGHT: usize = 8;

/// The ends A and B and the plug: the size of the per-end arrays of `State`,
/// which keep what each one has on the wire.
const TALKERS: usize = 3;

/// The half-bits of the longest frame on the wire: with `raw`, a packet with
/// the payload of an Unchunked Extended Message (2 + 2 + 260 bytes), else the
/// longest `HalfBits`.
#[cfg(feature = "raw")]
const WIRE_HALF_BITS: usize = crate::codec::bmc::max_packet_half_bits(
    crate::message::HEADER_BYTES
        + crate::message::extended::HEADER_BYTES
        + crate::message::extended::MAX_EXTENDED_BYTES,
);
#[cfg(not(feature = "raw"))]
const WIRE_HALF_BITS: usize = MAX_HALF_BITS;

/// The wire with Rp at the 3 A level (SinkTxOK) against a sink's Rd. This and
/// the constants below are the CC voltages of the node, by what the two ends
/// show on it.
pub const RD_SINK_TX_OK: Millivolts = Millivolts(1600);
/// The wire with Rp at the 1.5 A level (SinkTxNG) against a sink's Rd.
pub const RD_SINK_TX_NG: Millivolts = Millivolts(900);
/// A line that reads Ra when the cable has an e-marker and the end shows Rp
/// at the 3 A level.
pub const RA_SINK_TX_OK: Millivolts = Millivolts(500);
/// The same line with Rp at the 1.5 A level.
pub const RA_SINK_TX_NG: Millivolts = Millivolts(200);
/// The voltage of a line with Rp and nothing pulling it down.
pub const OPEN: Millivolts = Millivolts(3300);
/// The voltage of a line with VCONN on.
pub const VCONN: Millivolts = Millivolts(5000);

/// A port config whose thresholds sort the voltages above, with the timings
/// of the reference source.
#[cfg(feature = "source")]
pub const PORT_CONFIG: SourcePortConfig = SourcePortConfig {
    sink_tx_ok: CcThresholds {
        ra_min: Millivolts(250),
        rd_min: Millivolts(1000),
        open: Millivolts(2600),
    },
    sink_tx_ng: CcThresholds {
        ra_min: Millivolts(120),
        rd_min: Millivolts(600),
        open: Millivolts(2200),
    },
    attach_poll: Duration::from_millis(100),
    attach_debounce: Duration::from_millis(150),
    detach_poll: Duration::from_millis(50),
    detach_readings: 2,
};

/// A sink port's config for the voltages above: the vRd thresholds of USB
/// Type-C for connect, 1.5 A and 3 A, a line over 2.2 V (above Type-C's
/// 2.04 V at most for Rp, with room for the sim) as over range, and the VBUS
/// levels.
#[cfg(feature = "sink")]
pub const SINK_PORT_CONFIG: SinkPortConfig = SinkPortConfig {
    rp: RpThresholds {
        connect: Millivolts(200),
        medium: Millivolts(660),
        high: Millivolts(1230),
        over: Millivolts(2200),
    },
    vbus: Some(VbusThresholds {
        safe_0v: Millivolts(800),
        disconnect: Millivolts(3670),
        present: Millivolts(4750),
    }),
    attach_poll: Duration::from_millis(100),
    attach_debounce: Duration::from_millis(150),
    detach_poll: Duration::from_millis(50),
    detach_readings: 2,
};

/// Half-bit positions of a frame's edges, the release after the frame last.
type Edges = Vec<u16, { WIRE_HALF_BITS + 1 }>;

/// A virtual cable between two ends: the CC wire with the frames on it, the
/// terminations, VCONN and VBUS. `ends` gives the halves the ports use.
pub struct Cable {
    state: RefCell<State>,
}

impl Cable {
    /// An unplugged cable: all terminations open, VCONN off, VBUS at 0 mV.
    pub const fn new() -> Self {
        Cable {
            state: RefCell::new(State {
                plug: None,
                termination: [Termination::Open; 2],
                vconn: [[false; 2]; 2],
                vbus: Millivolts(0),
                forced: [[None; 2]; 2],
                phy_faults: [PhyFault::NONE; TALKERS],
                busy_until: [Instant::from_ticks(0); TALKERS],
                hold_until: [Instant::from_ticks(0); TALKERS],
                frames: Deque::new(),
                next_seq: 0,
                readers: [Reader {
                    seq: 0,
                    delivered: 0,
                }; TALKERS],
                listeners: [
                    WakerRegistration::new(),
                    WakerRegistration::new(),
                    WakerRegistration::new(),
                ],
            }),
        }
    }

    /// Plugs the cable in; `plug` says which line of each end is the CC wire.
    pub fn plug(&self, plug: Plug) {
        self.state.borrow_mut().plug = Some(plug);
    }

    /// Unplugs the cable. A frame on the wire ends where the plug came out: the
    /// rest never reaches the other end, not even after a replug.
    pub fn unplug(&self) {
        let mut state = self.state.borrow_mut();
        state.plug = None;
        let now = Instant::now();
        for frame in state.frames.iter_mut() {
            if frame.start <= now && now < frame.end && !frame.edges.is_empty() {
                let cut = ((now - frame.start).as_micros() * 1000 / HALF_BIT_NS) as u16;
                frame.edges.retain(|&edge| edge < cut);
                let _ = frame.edges.push(cut);
                frame.end = now;
            }
        }
    }

    /// Forces a fault on the line: `end` reads `line` at this voltage whatever
    /// the terminations say (VBUS on CC, a node cut off from its Rd); `None`
    /// clears it. The plug reads no lines: nothing happens for it.
    pub fn force_cc(&self, end: End, line: CcLine, reading: Option<Millivolts>) {
        if let Some(forced) = self.state.borrow_mut().forced.get_mut(end.index()) {
            forced[line.index()] = reading;
        }
    }

    /// Makes the PHY of `end` fail (`PhyFault`), for the error paths of the
    /// port; `PhyFault::NONE` ends it.
    pub fn fail_phy(&self, end: End, fault: PhyFault) {
        self.state.borrow_mut().phy_faults[end.index()] = fault;
    }

    /// Sets what the source supplies. A sink's `CcSense::vbus` reads it while
    /// the cable is plugged, and 0 mV when it is not.
    pub fn set_vbus(&self, vbus: Millivolts) {
        self.state.borrow_mut().vbus = vbus;
    }

    /// What `set_vbus` set last, plugged or not.
    pub fn vbus(&self) -> Millivolts {
        self.state.borrow().vbus
    }

    /// Whether a plug is in: `plug` was called and `unplug` not after it.
    pub fn is_plugged(&self) -> bool {
        self.state.borrow().plug.is_some()
    }

    /// The termination `end` set last; `Open` before it set any, and for
    /// the plug.
    pub fn termination(&self, end: End) -> Termination {
        self.state
            .borrow()
            .termination
            .get(end.index())
            .copied()
            .unwrap_or(Termination::Open)
    }

    /// VCONN as `end` set it, for CC1 and CC2 in this order; off for the
    /// plug.
    pub fn vconn(&self, end: End) -> [bool; 2] {
        self.state
            .borrow()
            .vconn
            .get(end.index())
            .copied()
            .unwrap_or([false; 2])
    }

    /// The PHY of the cable's plugs: it hears the frames of both ends and
    /// they hear its frames, while the cable is plugged. Pass any line; the
    /// plugs sit on the CC wire. Nothing answers on it unless a test drives
    /// it.
    pub fn cable_plug(&self) -> SimPhy<'_> {
        SimPhy {
            cable: self,
            end: End::Plug,
        }
    }

    /// The halves of both ends, in this order: the PHY and the CC half of end
    /// A, then the PHY and the CC half of end B.
    pub fn ends(&self) -> (SimPhy<'_>, SimCc<'_>, SimPhy<'_>, SimCc<'_>) {
        (
            SimPhy {
                cable: self,
                end: End::A,
            },
            SimCc {
                cable: self,
                end: End::A,
            },
            SimPhy {
                cable: self,
                end: End::B,
            },
            SimCc {
                cable: self,
                end: End::B,
            },
        )
    }
}

impl Default for Cable {
    fn default() -> Self {
        Self::new()
    }
}

/// How the plug sits: which line of each end is the CC wire, and whether the
/// cable has an e-marker (Ra on the other line of each end).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Plug {
    /// For each end (A, then B): the line that is the CC wire.
    pub wire: [CcLine; 2],
    /// Whether the cable has an e-marker: the end that shows Rp reads Ra on its
    /// line opposite the wire.
    pub e_marker: bool,
}

/// One of the two ends of a `Cable`, or its cable plug.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum End {
    /// The first end, the first PHY and CC pair `Cable::ends` returns.
    A,
    /// The second end.
    B,
    /// The cable's plugs (`Cable::cable_plug`): on the CC wire, they hear
    /// both ends and both ends hear them. A test drives them as an e-marker
    /// on SOP' and SOP''.
    Plug,
}

/// The faults `Cable::fail_phy` gives one end's PHY: while set, each
/// `CcPhy::transmit` returns `transmit` and puts nothing on the wire, each
/// `CcPhy::next_chunk` returns `receive` at once, and frames end `late`
/// earlier than they did.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PhyFault {
    /// What every transmit returns. It is `None` for a PHY that sends.
    pub transmit: Option<TxError>,
    /// What every receive returns. It is `None` for a PHY that receives.
    pub receive: Option<RxError>,
    /// How much earlier than on the wire each frame's end is stamped
    /// (`RxChunk::frame_end`): the port then seems that much late with its
    /// GoodCRC, as behind a busy executor.
    pub late: Duration,
}

impl PhyFault {
    /// A PHY without a fault.
    pub const NONE: PhyFault = PhyFault {
        transmit: None,
        receive: None,
        late: Duration::from_ticks(0),
    };
}

impl End {
    /// The index of the end in the per-end arrays of `State`.
    const fn index(self) -> usize {
        match self {
            End::A => 0,
            End::B => 1,
            End::Plug => 2,
        }
    }
}

/// The PHY (`CcPhy`) of one end of a `Cable`, from `Cable::ends`.
pub struct SimPhy<'a> {
    cable: &'a Cable,
    end: End,
}

impl CcPhy for SimPhy<'_> {
    type Frame = SimFrame;
    type Chunk<'b>
        = SimChunk
    where
        Self: 'b;

    const RX_TICK_HZ: u32 = RX_TICK_HZ;

    fn prepare(&mut self, half_bits: &HalfBits) -> SimFrame {
        // A `SimFrame` holds at least `MAX_HALF_BITS`.
        SimFrame::new(half_bits.words(), half_bits.len()).unwrap_or(SimFrame {
            words: Vec::new(),
            len: 0,
        })
    }

    fn prepare_from(&mut self, words: &[u32], len: usize) -> Option<SimFrame> {
        SimFrame::new(words, len)
    }

    /// Returns at once, but the frame occupies the line from the end of the
    /// last one this end sent, as a blocking transmit would.
    fn transmit(&mut self, line: CcLine, frame: &SimFrame) -> Result<TxReport, TxError> {
        if let Some(error) = self.fault().transmit {
            return Err(error);
        }
        let length = Duration::from_nanos(frame.len as u64 * HALF_BIT_NS);
        Ok(self.occupy(line, length, frame.edges()))
    }

    async fn next_chunk(&mut self, line: CcLine, timeout: Duration) -> Result<SimChunk, RxError> {
        if let Some(error) = self.fault().receive {
            return Err(error);
        }
        let listening = Instant::now().max(self.cable.state.borrow().busy_until[self.end.index()]);
        let deadline = listening + timeout;
        loop {
            let now = Instant::now();
            match self.poll(line, now, listening, deadline) {
                Ok(chunk) => return Ok(chunk),
                Err(Some(next)) => Timer::at(next).await,
                Err(None) if now >= deadline => return Err(RxError::Timeout),
                Err(None) => {
                    // A frame that started already is not for this line
                    // (unplugged meanwhile): only a later one wakes it.
                    let next = self.next_start().filter(|&start| start > now);
                    let wake_at = deadline.min(next.unwrap_or(deadline));
                    select(Timer::at(wake_at), self.next_frame()).await;
                }
            }
        }
    }

    fn line_idle(&mut self, line: CcLine) -> bool {
        let state = self.cable.state.borrow();
        let now = Instant::now();
        if !state.on_wire(self.end, line) {
            return true;
        }
        let quiet = state
            .frames
            .iter()
            .all(|frame| frame.end <= now || frame.start > now);
        quiet && state.busy_until[self.end.index()] <= now
    }

    fn transmit_carrier(&mut self, line: CcLine, duration: Duration) -> Result<(), TxError> {
        self.occupy(line, duration, Vec::new());
        Ok(())
    }

    fn flush_rx(&mut self) {
        let mut state = self.cable.state.borrow_mut();
        let reader = &mut state.readers[self.end.index()];
        if reader.delivered > 0 {
            *reader = Reader {
                seq: reader.seq + 1,
                delivered: 0,
            };
        }
    }

    /// Virtual time does not run during a busy wait: the next frame is
    /// scheduled later instead.
    fn hold_until(&mut self, at: Instant) {
        self.cable.state.borrow_mut().hold_until[self.end.index()] = at;
    }
}

impl SimPhy<'_> {
    /// The PHY fault `Cable::fail_phy` set for this end.
    fn fault(&self) -> PhyFault {
        self.cable.state.borrow().phy_faults[self.end.index()]
    }

    /// The chunk of the frame being read that has arrived by `now`. Returns
    /// `Err` with the time of the next interval, or with `None` if there is no
    /// frame to wait for (also when `line` is not the wire). A frame that
    /// started before `listening` went by while nobody listened: it is lost, as
    /// on a real PHY.
    fn poll(
        &self,
        line: CcLine,
        now: Instant,
        listening: Instant,
        deadline: Instant,
    ) -> Result<SimChunk, Option<Instant>> {
        let mut state = self.cable.state.borrow_mut();
        if !state.on_wire(self.end, line) {
            return Err(None);
        }
        let (frame_seq, frame_start) = loop {
            let reader = state.readers[self.end.index()];
            let Some(frame) = state.reading(self.end) else {
                return Err(None);
            };
            let reading = frame.seq == reader.seq && reader.delivered > 0;
            if reading || frame.start >= listening {
                break (frame.seq, frame.start);
            }
            let missed = frame.seq + 1;
            state.readers[self.end.index()] = Reader {
                seq: missed,
                delivered: 0,
            };
        };
        let reader = state.readers[self.end.index()];
        let reading = frame_seq == reader.seq && reader.delivered > 0;
        if !reading && frame_start >= deadline {
            return Err(None);
        }
        let Some(frame) = state.reading(self.end) else {
            return Err(None);
        };
        let seq = frame.seq;
        let delivered = if frame.seq == reader.seq {
            reader.delivered
        } else {
            0
        };
        let mut chunk = SimChunk {
            intervals: Vec::new(),
            ended: false,
            end: None,
        };
        let mut k = delivered;
        while k < frame.intervals() && !chunk.intervals.is_full() {
            let (ticks, at) = frame.interval(k);
            if at > now {
                break;
            }
            let _ = chunk.intervals.push(ticks);
            k += 1;
        }
        if chunk.intervals.is_empty() {
            return Err(Some(frame.interval(k).1));
        }
        chunk.ended = k == frame.intervals();
        if chunk.ended {
            let late = state.phy_faults[self.end.index()].late;
            chunk.end = Some(Instant::from_ticks(
                frame.end.as_ticks().saturating_sub(late.as_ticks()),
            ));
        }
        state.readers[self.end.index()] = if chunk.ended {
            Reader {
                seq: seq + 1,
                delivered: 0,
            }
        } else {
            Reader { seq, delivered: k }
        };
        Ok(chunk)
    }

    /// Puts a frame of `length` with `edges` on the wire from this end, after
    /// the gap (`INTER_FRAME_GAP`) and any hold (`hold_until`), and marks the
    /// frames it overlaps as corrupted. Returns the report with the time the
    /// frame ends.
    fn occupy(&mut self, line: CcLine, length: Duration, edges: Edges) -> TxReport {
        let mut state = self.cable.state.borrow_mut();
        let now = Instant::now();
        let last_heard = state
            .frames
            .iter()
            .map(|frame| frame.end)
            .filter(|&end| end <= now)
            .max();
        let own_last = state.busy_until[self.end.index()];
        let last = last_heard.map_or(own_last, |heard| heard.max(own_last));
        let start = now
            .max(last + INTER_FRAME_GAP)
            .max(state.hold_until[self.end.index()]);
        let end = start + length;
        state.busy_until[self.end.index()] = end;
        if state.on_wire(self.end, line) {
            let mut corrupted = false;
            for frame in state.frames.iter_mut() {
                if frame.from != self.end && frame.start < end && start < frame.end {
                    frame.corrupted = true;
                    corrupted = true;
                }
            }
            if state.frames.is_full() {
                state.frames.pop_front();
            }
            let seq = state.next_seq;
            state.next_seq += 1;
            for (index, listener) in state.listeners.iter_mut().enumerate() {
                if index != self.end.index() {
                    listener.wake();
                }
            }
            let _ = state.frames.push_back(Transmission {
                seq,
                from: self.end,
                start,
                end,
                edges,
                corrupted,
            });
        }
        TxReport { released_at: end }
    }

    /// Waits until the other end sends something.
    async fn next_frame(&self) {
        let seen = self.cable.state.borrow().next_seq;
        poll_fn(|context| {
            let mut state = self.cable.state.borrow_mut();
            if state.next_seq != seen {
                return Poll::Ready(());
            }
            state.listeners[self.end.index()].register(context.waker());
            Poll::Pending
        })
        .await
    }

    /// When the next frame from the other end starts. Returns `None` if none is
    /// queued.
    fn next_start(&self) -> Option<Instant> {
        let state = self.cable.state.borrow();
        state.reading(self.end).map(|frame| frame.start)
    }
}

/// The CC half of one end of a `Cable`, from `Cable::ends`: it reads the
/// line voltages (`CcSense`) and sets the termination (`CcTermination`) and
/// VCONN (`Vconn`).
#[derive(Clone, Copy)]
pub struct SimCc<'a> {
    cable: &'a Cable,
    end: End,
}

impl CcSense for SimCc<'_> {
    fn read(&mut self) -> [Millivolts; 2] {
        let state = self.cable.state.borrow();
        let forced = state.forced[self.end.index()];
        [CcLine::Cc1, CcLine::Cc2]
            .map(|line| forced[line.index()].unwrap_or_else(|| state.voltage(self.end, line)))
    }

    /// The source's VBUS (`Cable::set_vbus`) while the cable is plugged, else
    /// 0 mV.
    fn vbus(&mut self) -> Option<Millivolts> {
        let state = self.cable.state.borrow();
        Some(if state.plug.is_some() {
            state.vbus
        } else {
            Millivolts(0)
        })
    }
}

impl CcTermination for SimCc<'_> {
    fn set(&mut self, termination: Termination) {
        self.cable.state.borrow_mut().termination[self.end.index()] = termination;
    }
}

impl Vconn for SimCc<'_> {
    fn set(&mut self, line: CcLine, on: bool) {
        self.cable.state.borrow_mut().vconn[self.end.index()][line.index()] = on;
    }
}

/// A piece of a frame for the receive path: at most `CHUNK` intervals, in
/// ticks of `RX_TICK_HZ`.
pub struct SimChunk {
    intervals: Vec<u32, CHUNK>,
    /// Whether the chunk ends the frame (`RxChunk::frame_ended`).
    ended: bool,
    /// When the frame ended on the wire, on the chunk that ends it
    /// (`RxChunk::frame_end`).
    end: Option<Instant>,
}

impl RxChunk for SimChunk {
    type Intervals<'a> = core::iter::Copied<core::slice::Iter<'a, u32>>;

    fn intervals(&self) -> Self::Intervals<'_> {
        self.intervals.iter().copied()
    }

    fn frame_ended(&self) -> bool {
        self.ended
    }

    fn frame_end(&self) -> Option<Instant> {
        self.end
    }

    fn overrun(&self) -> bool {
        false
    }
}

/// A frame prepared for the wire: its half-bits, as `HalfBits::words`. Not
/// its edges, which take 16 times the room in each of the port's GoodCRCs.
pub struct SimFrame {
    words: Vec<u32, { WIRE_HALF_BITS.div_ceil(WORD_BITS) }>,
    /// The number of half-bits.
    len: usize,
}

impl SimFrame {
    /// Takes `len` half-bits from `words`. Returns `None` if `words` holds
    /// fewer than `len`, or `len` is longer than the longest frame on the wire.
    fn new(words: &[u32], len: usize) -> Option<Self> {
        let words = Vec::from_slice(words.get(..len.div_ceil(WORD_BITS))?).ok()?;
        Some(SimFrame { words, len })
    }

    /// The positions of the half-bits where the level changes, the line being
    /// high before the frame, and the end of the frame last.
    fn edges(&self) -> Edges {
        let mut edges = Edges::new();
        let mut level = true;
        for i in 0..self.len {
            let high = (self.words[i / WORD_BITS] >> (i % WORD_BITS)) & 1 == 1;
            if high != level {
                let _ = edges.push(i as u16);
                level = high;
            }
        }
        let _ = edges.push(self.len as u16);
        edges
    }
}

/// What the cable holds: the plug, the ends' settings and the frames on the
/// wire.
struct State {
    /// How the cable is plugged. It is `None` while unplugged.
    plug: Option<Plug>,
    /// What each end (A, then B) set (`CcTermination`).
    termination: [Termination; 2],
    /// VCONN as each end (A, then B) set it, for CC1 and CC2.
    vconn: [[bool; 2]; 2],
    /// What the source supplies, as the test or a simulated supply sets it.
    vbus: Millivolts,
    /// A fault on a line, as one end reads it (`Cable::force_cc`).
    forced: [[Option<Millivolts>; 2]; 2],
    /// A PHY fault of each end (`Cable::fail_phy`).
    phy_faults: [PhyFault; TALKERS],
    /// When this end's last frame ends.
    busy_until: [Instant; TALKERS],
    /// This end's next frame starts no earlier (`CcPhy::hold_until`).
    hold_until: [Instant; TALKERS],
    /// The frames on the wire, the oldest first.
    frames: Deque<Transmission, IN_FLIGHT>,
    /// The number of the next frame (`Transmission::seq`).
    next_seq: u32,
    /// Where the receiver of each end is.
    readers: [Reader; TALKERS],
    /// A receiver waiting for another end to start a frame.
    listeners: [WakerRegistration; TALKERS],
}

impl State {
    /// Whether `line` of `end` is the CC wire. The plug is on it whatever line
    /// it is given, while the cable is plugged.
    fn on_wire(&self, end: End, line: CcLine) -> bool {
        self.plug
            .is_some_and(|plug| end == End::Plug || plug.wire[end.index()] == line)
    }

    /// The voltage on the CC wire from the two terminations: Rp against Rd by
    /// the level of Rp, an open wire with Rp alone, else 0 mV.
    fn wire_voltage(&self) -> Millivolts {
        match (self.termination[0], self.termination[1]) {
            (Termination::Rp(rp), Termination::Rd) | (Termination::Rd, Termination::Rp(rp)) => {
                match rp {
                    Rp::SinkTxOk => RD_SINK_TX_OK,
                    Rp::SinkTxNg => RD_SINK_TX_NG,
                }
            }
            (Termination::Rp(_), _) | (_, Termination::Rp(_)) => OPEN,
            _ => Millivolts(0),
        }
    }

    /// The voltage `end` reads on `line`: VCONN if it supplies it, the wire's
    /// on the CC wire, else the Ra, open or 0 mV that its termination gives.
    fn voltage(&self, end: End, line: CcLine) -> Millivolts {
        if self.vconn[end.index()][line.index()] {
            return VCONN;
        }
        let own = self.termination[end.index()];
        let Some(plug) = self.plug else {
            return if matches!(own, Termination::Rp(_)) {
                OPEN
            } else {
                Millivolts(0)
            };
        };
        if plug.wire[end.index()] == line {
            return self.wire_voltage();
        }
        match own {
            Termination::Rp(Rp::SinkTxOk) if plug.e_marker => RA_SINK_TX_OK,
            Termination::Rp(Rp::SinkTxNg) if plug.e_marker => RA_SINK_TX_NG,
            Termination::Rp(_) => OPEN,
            _ => Millivolts(0),
        }
    }

    /// The next frame from the other end this reader has not finished.
    fn reading(&self, end: End) -> Option<&Transmission> {
        let reader = self.readers[end.index()];
        self.frames
            .iter()
            .find(|frame| frame.seq >= reader.seq && frame.from != end && !frame.edges.is_empty())
    }
}

/// A frame on the wire.
struct Transmission {
    /// The number of the frame, in the order sent (`State::next_seq`).
    seq: u32,
    /// The end that sent it.
    from: End,
    /// When the frame starts on the wire.
    start: Instant,
    /// When the frame ends, or was cut by an unplug.
    end: Instant,
    /// Half-bit positions of the edges, the release after the frame last.
    /// Empty for a BIST carrier, which nobody decodes.
    edges: Edges,
    /// Whether a frame of another end overlapped this one: its intervals reach
    /// the receivers wrong (`interval`).
    corrupted: bool,
}

impl Transmission {
    /// When edge `k` is on the wire.
    fn edge_time(&self, k: usize) -> Instant {
        self.start + Duration::from_nanos(u64::from(self.edges[k]) * HALF_BIT_NS)
    }

    /// The number of intervals a receiver gets, the 0 that ends them included.
    fn intervals(&self) -> usize {
        // One per pair of edges, then the 0 that ends the data.
        self.edges.len()
    }

    /// Interval `k` and when the receiver has it.
    fn interval(&self, k: usize) -> (u32, Instant) {
        if k + 1 == self.edges.len() {
            return (0, self.end + IDLE_END);
        }
        let halves = u32::from(self.edges[k + 1] - self.edges[k]);
        let mut ticks = halves * UI_TICKS / 2;
        // Two talkers at once: every fifth edge lands somewhere else.
        if self.corrupted && k % 5 == 4 {
            ticks = ticks / 3 + 1;
        }
        (ticks, self.edge_time(k + 1))
    }
}

/// Where an end's receiver is in the frames on the wire.
#[derive(Clone, Copy)]
struct Reader {
    /// The number of the frame being read, or of the first one not read yet.
    seq: u32,
    /// The intervals of that frame already handed over.
    delivered: usize,
}
