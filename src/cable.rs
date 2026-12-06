//! What a VCONN source says to the cable plugs on SOP' and SOP'', for both
//! engines: the Soft Reset of a plug (9.2.26.2.3, 9.2.26.2.4) and a
//! question with its answer, either ended by a message of the partner on
//! SOP, which the engine handles as in Ready.

use embassy_sync::blocking_mutex::raw::RawMutex;

use crate::codec::frame::Sop;
use crate::message::Message;
use crate::message::header::{ControlType, Sender, SpecRevision};
use crate::message::vdm::{CommandType, VdmHeader};
use crate::port::{AmsStep, PortHandle, ReceiveError, SendError};
use crate::spec::SENDER_RESPONSE;

/// The plugs a VCONN source talks to: SOP', and SOP'' when the cable has a
/// far end plug (`CableCapabilities::sop_double_prime`).
pub(crate) fn plugs(far: bool) -> &'static [Sop] {
    if far {
        &[Sop::SopPrime, Sop::SopDoublePrime]
    } else {
        &[Sop::SopPrime]
    }
}

/// How a plug took its Soft_Reset.
pub(crate) enum PlugReset {
    /// Accept came: its protocol layer and ours on that SOP* start over.
    Accepted,
    /// No GoodCRC: no PD capable plug there (8.6.1.2.1).
    Silent,
    /// GoodCRC but no Accept in time, or another answer.
    NotAccepted,
    /// The partner's message came first: ours was discarded, or the wait
    /// for the Accept ended with it.
    Partner(Option<Message>),
}

/// Soft-resets the plug on `sop`, inside an AMS of ours: the protocol layer of
/// that SOP* starts over, then Soft_Reset, then Accept within
/// SenderResponseTimer.
///
/// # Errors
///
/// Returns `Err` with `SendError::HardReset` or `NotAttached` if a Hard
/// Reset or a detach comes on the way.
pub(crate) async fn soft_reset<M: RawMutex, R>(
    port: &mut PortHandle<'_, M, R>,
    sop: Sop,
) -> Result<PlugReset, SendError> {
    port.reset_protocol_on(sop).await?;
    let soft_reset = Message::control_unchecked(
        ControlType::SoftReset,
        Sender::PortToCable,
        SpecRevision::V3,
    );
    match port.send_on(sop, soft_reset).await {
        Ok(()) => {}
        Err(SendError::Discarded) => return Ok(PlugReset::Partner(None)),
        Err(SendError::NoGoodCrc | SendError::Transmit) => return Ok(PlugReset::Silent),
        Err(e) => return Err(e),
    }
    match port.receive_on_or_partner(sop, SENDER_RESPONSE).await {
        Ok((from, m)) if from == sop && m.is(ControlType::Accept) => Ok(PlugReset::Accepted),
        Ok((from, _)) if from == sop => Ok(PlugReset::NotAccepted),
        Ok((_, m)) => Ok(PlugReset::Partner(Some(m))),
        Err(ReceiveError::Timeout) => Ok(PlugReset::NotAccepted),
        Err(ReceiveError::HardReset) => Err(SendError::HardReset),
        Err(ReceiveError::Detached) => Err(SendError::NotAttached),
    }
}

/// Whether `answer` is a Structured VDM BUSY: the request may go again after
/// tVDMBusy (7.31.11.4).
pub(crate) fn is_busy(answer: &Message) -> bool {
    matches!(
        answer.vdm_header(),
        Some(VdmHeader::Structured(header)) if header.command_type == CommandType::Busy
    )
}

/// What a question to a plug brought (`ask`).
pub(crate) enum PlugAnswer {
    /// The plug's answer.
    Answer(Message),
    /// No GoodCRC: no PD capable plug there (8.6.1.2.1).
    Silent,
    /// GoodCRC but no answer in time.
    NoAnswer,
    /// The partner's message came first, see `PlugReset::Partner`.
    Partner(Option<Message>),
}

/// Asks the plug on `sop` a `question` as the `step` of an AMS (an AMS of
/// its own: collision avoidance first, 7.2), and waits for its answer within
/// SenderResponseTimer.
///
/// # Errors
///
/// Returns `Err` with `SendError::HardReset` or `NotAttached` if a Hard
/// Reset or a detach comes on the way.
pub(crate) async fn ask<M: RawMutex, R>(
    port: &mut PortHandle<'_, M, R>,
    sop: Sop,
    question: Message,
    step: AmsStep,
) -> Result<PlugAnswer, SendError> {
    let sent = match step {
        AmsStep::Start => port.send_first_on(sop, question).await,
        AmsStep::Continue => port.send_on(sop, question).await,
    };
    match sent {
        Ok(()) => {}
        Err(SendError::Discarded) => return Ok(PlugAnswer::Partner(None)),
        Err(SendError::NoGoodCrc | SendError::Transmit) => return Ok(PlugAnswer::Silent),
        Err(e) => return Err(e),
    }
    match port.receive_on_or_partner(sop, SENDER_RESPONSE).await {
        Ok((from, m)) if from == sop => Ok(PlugAnswer::Answer(m)),
        Ok((_, m)) => Ok(PlugAnswer::Partner(Some(m))),
        Err(ReceiveError::Timeout) => Ok(PlugAnswer::NoAnswer),
        Err(ReceiveError::HardReset) => Err(SendError::HardReset),
        Err(ReceiveError::Detached) => Err(SendError::NotAttached),
    }
}
