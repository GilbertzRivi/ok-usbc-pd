//! A cable's e-marker on the cable plug end of the virtual cable
//! (`Cable::cable_plug`): powered while either end sources VCONN, it
//! acknowledges SOP' and, with a far plug, SOP'' with GoodCRC, answers
//! Discover Identity on SOP' (8.7.1.2: never on SOP''), Get_Status with the
//! plug's Status (Table 6.52) and Soft_Reset with Accept. Built on the codec
//! and the message layer, as the scripted sink.

use super::{CHUNK_GAP, T_RECEIVE};
use embassy_time::{Duration, Instant, Timer};
use ok_usbc_pd::codec::bmc::HalfBits;
use ok_usbc_pd::codec::decoder::{Decoder, Receive};
use ok_usbc_pd::codec::frame::{Frame, Sop};
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::blocks::CableStatus;
use ok_usbc_pd::message::header::{ControlType, ExtendedType, MessageType, Sender, SpecRevision};
use ok_usbc_pd::message::vdm::{Command, CommandType, VdmHeader};
use ok_usbc_pd::message::vdo::{
    ActiveCableVdo1, ActiveCableVdo2, CableEnd, PassiveCableVdo, UsbSpeed,
};
use ok_usbc_pd::phy::{CcLine, CcPhy, RxError};
use ok_usbc_pd::sim::{Cable, End, RX_TICK_HZ, SimPhy};
use ok_usbc_pd::units::Milliamps;

/// The time from the GoodCRC to the answer. The plug answers well within
/// tReceiverResponse (15 ms).
const ANSWER_DELAY: Duration = Duration::from_millis(1);
/// Structured VDM, PD SID, version 2.0, ACK, Discover Identity.
const DISCOVER_IDENTITY_ACK: u32 = 0xFF00_0000 | 1 << 15 | 0b01 << 13 | 0b01 << 6 | 1;
/// The Product Type (UFP) of a passive cable, 0b011, at its place in the ID
/// Header VDO (Table 6.34).
const PRODUCT_TYPE_PASSIVE: u32 = 0b011 << 27;
/// The Product Type (UFP) of an active cable, 0b100, at its place in the ID
/// Header VDO (Table 6.34).
const PRODUCT_TYPE_ACTIVE: u32 = 0b100 << 27;

/// The e-marker of a simulated cable: one SOP' plug and, with `far_plug`, a
/// SOP'' plug, behind one `run` loop.
pub struct EMarker<'a> {
    cable: &'a Cable,
    /// The PHY of the cable plug end of the cable.
    phy: SimPhy<'a>,
    /// Decodes the chunks `phy` captured from CC1.
    decoder: Decoder,
    /// The Discover Identity ACK's objects after the VDM Header: ID Header,
    /// Cert Stat, Product, the cable VDOs.
    pub identity: Vec<u32>,
    /// The far plug answers on SOP''.
    pub far_plug: bool,
    /// The Status of the SOP' and the SOP'' plug.
    pub status: [CableStatus; 2],
    /// Acknowledges frames with GoodCRC.
    pub good_crc: bool,
    /// The MessageID of the next message of the SOP' and the SOP'' plug, each
    /// 0 to 7.
    tx_message_id: [u8; 2],
    /// Every message the plugs received, with its SOP*.
    pub heard: Vec<(Sop, Message)>,
}

/// The place of a plug in the arrays of `EMarker`: 0 for SOP', 1 for SOP''.
/// Returns `None` for any other SOP*.
fn index(sop: Sop) -> Option<usize> {
    match sop {
        Sop::SopPrime => Some(0),
        Sop::SopDoublePrime => Some(1),
        _ => None,
    }
}

impl<'a> EMarker<'a> {
    /// A passive cable: 5 A or 3 A, 50 V or 20 V, EPR Capable or not.
    pub fn passive(cable: &'a Cable, current: Milliamps, max_vbus_50v: bool, epr: bool) -> Self {
        let vdo = PassiveCableVdo {
            hw_version: 1,
            fw_version: 1,
            vdo_version: 0,
            far_end: CableEnd::TypeC,
            epr_capable: epr,
            latency: 1,
            vconn_required: false,
            max_vbus_50v,
            vbus_current: current,
            highest_speed: UsbSpeed::Usb2,
        };
        EMarker::new(cable, vec![PRODUCT_TYPE_PASSIVE, 0, 0, vdo.bits()], false)
    }

    /// An active cable with VBUS through it at 5 A, a SOP'' controller when
    /// `far_plug`, and this Maximum Operating Temperature.
    pub fn active(cable: &'a Cable, epr: bool, far_plug: bool, max_temperature: u8) -> Self {
        let vdo1 = ActiveCableVdo1 {
            hw_version: 1,
            fw_version: 1,
            vdo_version: 0b011,
            far_end: CableEnd::TypeC,
            epr_capable: epr,
            latency: 1,
            both_ends_active: far_plug,
            max_vbus_50v: epr,
            sbu_supported: false,
            sbu_active: false,
            vbus_current: Milliamps(5000),
            vbus_through_cable: true,
            sop_double_prime: far_plug,
            highest_speed: UsbSpeed::Gen2,
        };
        let vdo2 = ActiveCableVdo2 {
            max_operating_temperature: max_temperature,
            shutdown_temperature: max_temperature + 10,
            u3_power: 0,
            u3_through_u3s: false,
            optical: false,
            retimer: true,
            usb4: true,
            usb2_hub_hops: 0,
            usb2: true,
            usb3_2: true,
            two_lanes: true,
            optically_isolated: false,
            usb4_asymmetric: false,
            gen2_or_higher: true,
        };
        EMarker::new(
            cable,
            vec![PRODUCT_TYPE_ACTIVE, 0, 0, vdo1.bits(), vdo2.bits()],
            far_plug,
        )
    }

    /// An e-marker with the Discover Identity ACK objects `identity`.
    fn new(cable: &'a Cable, identity: Vec<u32>, far_plug: bool) -> Self {
        EMarker {
            cable,
            phy: cable.cable_plug(),
            decoder: Decoder::new(
                RX_TICK_HZ,
                Receive::new(&[Sop::Sop, Sop::SopPrime, Sop::SopDoublePrime]).with_cable_reset(),
            ),
            identity,
            far_plug,
            status: [CableStatus::default(); 2],
            good_crc: true,
            tx_message_id: [0; 2],
            heard: Vec::new(),
        }
    }

    /// VCONN from either end: the source's, or the sink's after a VCONN
    /// Swap.
    fn powered(&self) -> bool {
        let vconn = |end| self.cable.vconn(end).contains(&true);
        self.cable.is_plugged() && (vconn(End::A) || vconn(End::B))
    }

    /// Puts `frame` on CC1 now. A transmit error is dropped.
    fn transmit(&mut self, frame: Frame) {
        let half_bits = HalfBits::from(&frame);
        let frame = self.phy.prepare(&half_bits);
        let _ = self.phy.transmit(CcLine::Cc1, &frame);
    }

    /// Waits up to 1 s for the next frame. Returns `None` if none ends in
    /// time, or if the decoder dropped it.
    async fn next_frame(&mut self) -> Option<Frame> {
        let mut wait = Duration::from_secs(1);
        loop {
            match self.phy.next_chunk(CcLine::Cc1, wait).await {
                Ok(chunk) => {
                    if let Some(frame) = self.decoder.feed(&chunk) {
                        return frame.ok();
                    }
                    wait = CHUNK_GAP;
                }
                Err(RxError::Timeout) => {
                    self.decoder.reset();
                    return None;
                }
                Err(error) => panic!("{error:?}"),
            }
        }
    }

    /// Our message on `sop` with the plug's next MessageID, until its
    /// GoodCRC or after nRetryCount retries.
    async fn send(&mut self, sop: Sop, mut message: Message) {
        let Some(plug) = index(sop) else { return };
        let id = self.tx_message_id[plug];
        message.set_message_id(id);
        for _ in 0..=2 {
            self.transmit(Frame::Packet(message.to_packet_unchecked(sop)));
            let deadline = Instant::now() + T_RECEIVE;
            while Instant::now() < deadline {
                let Some(Frame::Packet(packet)) = self.next_frame().await else {
                    break;
                };
                let Some(reply) = Message::from_packet(&packet) else {
                    continue;
                };
                if packet.sop() == sop
                    && reply.is(ControlType::GoodCrc)
                    && reply.header().message_id() == id
                {
                    self.tx_message_id[plug] = (id + 1) % 8;
                    return;
                }
            }
        }
        self.tx_message_id[plug] = (id + 1) % 8;
    }

    /// Whether a plug answers on `sop`: SOP' always, SOP'' with a far plug.
    fn answers_on(&self, sop: Sop) -> bool {
        sop == Sop::SopPrime || sop == Sop::SopDoublePrime && self.far_plug
    }

    /// Answers what the plugs receive, until the test drops the future.
    pub async fn run(&mut self) -> ! {
        loop {
            let packet = match self.next_frame().await {
                Some(Frame::Packet(packet)) => packet,
                // 7.1.3.1, 7.1.4: the plugs start over.
                Some(Frame::Reset(_)) => {
                    self.tx_message_id = [0; 2];
                    continue;
                }
                None => {
                    if !self.powered() {
                        self.tx_message_id = [0; 2];
                    }
                    continue;
                }
                // The plug lends no long buffer.
                Some(_) => continue,
            };
            let sop = packet.sop();
            if !self.powered() || !self.answers_on(sop) {
                continue;
            }
            let Some(message) = Message::from_packet(&packet) else {
                continue;
            };
            if message.is(ControlType::GoodCrc) {
                continue;
            }
            // 6.1.3: a plug answers in the revision it was asked in, at
            // most 3.0.
            let revision = match message.header().spec_revision() {
                SpecRevision::V1 | SpecRevision::V2 => SpecRevision::V2,
                _ => SpecRevision::V3,
            };
            if self.good_crc {
                let mut good_crc =
                    Message::control(ControlType::GoodCrc, Sender::CablePlug, revision).unwrap();
                good_crc.set_message_id(message.header().message_id());
                self.transmit(Frame::Packet(good_crc.to_packet_unchecked(sop)));
            } else {
                continue;
            }
            self.heard.push((sop, message.clone()));
            Timer::after(ANSWER_DELAY).await;
            let plug = index(sop).unwrap_or(0);
            let answer = match message.message_type() {
                MessageType::Data(_) if sop == Sop::SopPrime => match message.vdm_header() {
                    Some(VdmHeader::Structured(vdm))
                        if vdm.command == Command::DiscoverIdentity
                            && vdm.command_type == CommandType::Request =>
                    {
                        let mut objects = vec![DISCOVER_IDENTITY_ACK];
                        objects.extend_from_slice(&self.identity);
                        Message::data(
                            ok_usbc_pd::message::header::DataType::VendorDefined,
                            Sender::CablePlug,
                            revision,
                            &objects,
                        )
                    }
                    _ => None,
                },
                MessageType::Control(ControlType::GetStatus) => Message::extended(
                    ExtendedType::Status,
                    Sender::CablePlug,
                    revision,
                    &self.status[plug].bytes(),
                ),
                MessageType::Control(ControlType::SoftReset) => {
                    self.tx_message_id[plug] = 0;
                    Some(
                        Message::control(ControlType::Accept, Sender::CablePlug, revision).unwrap(),
                    )
                }
                _ => None,
            };
            if let Some(answer) = answer {
                self.send(sop, answer).await;
            }
        }
    }
}
