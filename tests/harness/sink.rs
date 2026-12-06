//! A sink driven by the test, on the far end of the virtual cable: it shows
//! Rd, answers frames with GoodCRC (unless told not to) and sends what the
//! test asks for, with its own MessageID and retries. Built on the codec and
//! the message layer, not on a port, so a test controls every frame.

use super::{CHUNK_GAP, T_RECEIVE};
use embassy_time::{Duration, Instant};
use ok_usbc_pd::codec::bmc::{HalfBits, LongHalfBits};
use ok_usbc_pd::codec::decoder::{Decoder, Receive};
use ok_usbc_pd::codec::frame::{Frame, Reset, Sop};
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::header::{
    ControlType, DataRole, MessageType, PowerRole, Sender, SpecRevision,
};
use ok_usbc_pd::phy::{CcLine, CcPhy, CcTermination, Rp, RxError, Termination};
use ok_usbc_pd::sim::{RX_TICK_HZ, SimCc, SimPhy};

/// The sender of the sink's messages: a port that is Sink and UFP.
pub const SINK: Sender = Sender::Port {
    power: PowerRole::Sink,
    data: DataRole::Ufp,
};

/// What `SimSink::hear` heard on the line.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Heard {
    /// A message other than GoodCRC, with the time its EOP was on the line, as
    /// far as the sink can tell.
    Message {
        sop: Sop,
        message: Message,
        at: Instant,
    },
    /// A GoodCRC, with the MessageID and the spec revision from its header and
    /// the time as in `Message`.
    GoodCrc {
        sop: Sop,
        message_id: u8,
        revision: SpecRevision,
        at: Instant,
    },
    /// A Hard Reset ordered set.
    HardReset,
    /// A Cable Reset, or a frame the decoder dropped.
    Rejected,
}

/// A scripted port partner at the far end of the virtual cable: a sink, or a
/// source (`SimSink::source`).
pub struct SimSink<'a> {
    phy: SimPhy<'a>,
    cc: SimCc<'a>,
    /// The CC line the sink transmits and listens on.
    line: CcLine,
    /// Decodes the chunks `phy` captured from the line.
    decoder: Decoder,
    /// The MessageID of the next message `send` transmits, 0 to 7.
    tx_message_id: u8,
    /// Who the GoodCRCs come from.
    sender: Sender,
    /// Whether `hear` answers a message with a GoodCRC.
    pub good_crc: bool,
    /// The spec revision the tests use for the messages they build for this
    /// sink; `SimSink` itself does not read it.
    pub revision: SpecRevision,
    /// Every frame this sink transmitted, with when it left.
    pub sent: Vec<(Instant, Frame)>,
}

impl<'a> SimSink<'a> {
    pub fn new(phy: SimPhy<'a>, mut cc: SimCc<'a>, line: CcLine) -> Self {
        cc.set(Termination::Rd);
        let all = [Sop::Sop, Sop::SopPrime, Sop::SopDoublePrime];
        SimSink {
            phy,
            cc,
            line,
            decoder: Decoder::new(RX_TICK_HZ, Receive::new(&all).with_cable_reset()),
            tx_message_id: 0,
            sender: SINK,
            good_crc: true,
            revision: SpecRevision::V3,
            sent: Vec::new(),
        }
    }

    /// The same as a source, for a sink port: Rp instead of Rd, GoodCRCs
    /// from Source/DFP.
    #[allow(dead_code)]
    pub fn source(phy: SimPhy<'a>, cc: SimCc<'a>, line: CcLine, rp: Rp) -> Self {
        let mut partner = SimSink::new(phy, cc, line);
        partner.cc.set(Termination::Rp(rp));
        partner.sender = Sender::SOURCE_DFP;
        partner
    }

    /// A source's collision avoidance by hand (7.2).
    #[allow(dead_code)]
    pub fn set_rp(&mut self, rp: Rp) {
        self.cc.set(Termination::Rp(rp));
    }

    /// MessageIDs start over, as after a Hard Reset.
    #[allow(dead_code)]
    pub fn reset_message_id(&mut self) {
        self.tx_message_id = 0;
    }

    /// Puts `frame` on the line now and records it in `sent`.
    pub fn transmit(&mut self, frame: Frame) {
        let half_bits = HalfBits::from(&frame);
        self.sent.push((Instant::now(), frame));
        let frame = self.phy.prepare(&half_bits);
        self.phy.transmit(self.line, &frame).unwrap();
    }

    /// Puts a frame longer than `HalfBits` holds on the line now. It is not
    /// recorded in `sent`, which holds `Frame`s.
    #[allow(dead_code)]
    pub fn transmit_long(&mut self, long: &LongHalfBits) {
        let frame = self.phy.prepare_from(long.words(), long.len()).unwrap();
        self.phy.transmit(self.line, &frame).unwrap();
    }

    /// Waits up to `timeout` for the next frame and sends a GoodCRC for a
    /// message when `good_crc` is on. Returns `None` if no frame ends in
    /// time.
    pub async fn hear(&mut self, timeout: Duration) -> Option<Heard> {
        let mut wait = timeout;
        let frame = loop {
            match self.phy.next_chunk(self.line, wait).await {
                Ok(chunk) => {
                    if let Some(frame) = self.decoder.feed(&chunk) {
                        break frame;
                    }
                    wait = CHUNK_GAP;
                }
                Err(RxError::Timeout) => {
                    self.decoder.reset();
                    return None;
                }
                Err(error) => panic!("{error:?}"),
            }
        };
        let at = Instant::now();
        let packet = match frame {
            Ok(Frame::Packet(packet)) => packet,
            Ok(Frame::Reset(Reset::Hard)) => return Some(Heard::HardReset),
            // `Frame::Long` too: the scripted end lends no long buffer.
            Ok(_) | Err(_) => return Some(Heard::Rejected),
        };
        let message = Message::from_packet(&packet).unwrap();
        let header = message.header();
        if header.message_type() == MessageType::Control(ControlType::GoodCrc) {
            return Some(Heard::GoodCrc {
                sop: packet.sop(),
                message_id: header.message_id(),
                revision: header.spec_revision(),
                at,
            });
        }
        if self.good_crc {
            let mut good_crc =
                Message::control(ControlType::GoodCrc, self.sender, header.spec_revision())
                    .unwrap();
            good_crc.set_message_id(header.message_id());
            self.transmit(Frame::Packet(good_crc.to_packet_unchecked(packet.sop())));
        }
        Some(Heard::Message {
            sop: packet.sop(),
            message,
            at,
        })
    }

    /// Waits for the next message, skipping GoodCRCs and rejected frames.
    /// Returns `None` if no message comes within `timeout`.
    pub async fn hear_message(&mut self, timeout: Duration) -> Option<Message> {
        let deadline = Instant::now() + timeout;
        loop {
            let left = deadline.checked_duration_since(Instant::now())?;
            match self.hear(left).await? {
                Heard::Message { message, .. } => return Some(message),
                _ => continue,
            }
        }
    }

    /// Sends a message with this sink's next MessageID and waits for its
    /// GoodCRC, retrying nRetryCount times (Table 7.11). Returns `None` if no
    /// GoodCRC for the message comes.
    pub async fn send(&mut self, mut message: Message) -> Option<Heard> {
        message.set_message_id(self.tx_message_id);
        let id = self.tx_message_id;
        for _ in 0..=2 {
            self.transmit(Frame::Packet(message.to_packet_unchecked(Sop::Sop)));
            let deadline = Instant::now() + T_RECEIVE;
            while let Some(left) = deadline.checked_duration_since(Instant::now()) {
                match self.hear(left).await {
                    Some(good_crc @ Heard::GoodCrc { message_id, .. }) if message_id == id => {
                        self.tx_message_id = (id + 1) % 8;
                        return Some(good_crc);
                    }
                    Some(_) => continue,
                    None => break,
                }
            }
        }
        None
    }
}
