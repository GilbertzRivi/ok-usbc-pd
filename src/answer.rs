//! What both engines answer the same way, whatever their role: Vendor_Defined
//! messages, Get_Manufacturer_Info, and the messages that have no place in
//! Ready. Each engine sends the answer with its own sender and goes to its
//! own state.

use heapless::Vec;

use crate::message::Message;
use crate::message::blocks::{MAX_MANUFACTURER_STRING, ManufacturerInfo, ManufacturerInfoTarget};
use crate::message::header::{ControlType, Sender, SpecRevision};
use crate::message::vdm::{Command, CommandType, Identity, PD_SID, SvdmVersion, VdmHeader};
use crate::spec::NO_VID;

/// What `vdm_action` decides for a Vendor_Defined message from the partner.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum VdmAction {
    /// Send this message as the answer.
    Answer(Message),
    /// No answer: not a request, or an Attention.
    Ignore,
    /// An unstructured VDM: Not_Supported in PD 3.x, silence in PD 2.0.
    NotSupported,
}

impl VdmAction {
    /// The message to send for this action, from `sender` at `revision`:
    /// the answer, or Not_Supported in PD 3.x. Returns `None` if nothing goes
    /// out.
    pub fn message(self, sender: Sender, revision: SpecRevision) -> Option<Message> {
        match self {
            VdmAction::Answer(answer) => Some(answer),
            VdmAction::NotSupported if revision.is_pd3() => {
                Some(Message::not_supported_unchecked(sender, revision))
            }
            VdmAction::NotSupported | VdmAction::Ignore => None,
        }
    }
}

/// What a Vendor_Defined message `request` gets back: `identity_ack` of the
/// SVDM version to answer in for Discover Identity, a NAK from `sender` for
/// every other structured request (6.4.12).
pub(crate) fn vdm_action(
    request: &Message,
    sender: Sender,
    revision: SpecRevision,
    identity_ack: impl FnOnce(SvdmVersion) -> Message,
) -> VdmAction {
    let Some(VdmHeader::Structured(vdm)) = request.vdm_header() else {
        return VdmAction::NotSupported;
    };
    if vdm.command_type != CommandType::Request || vdm.command == Command::Attention {
        return VdmAction::Ignore;
    }
    let version = SvdmVersion::for_revision(revision).answering(vdm.version);
    if vdm.svid == PD_SID && vdm.command == Command::DiscoverIdentity {
        return VdmAction::Answer(identity_ack(version));
    }
    VdmAction::Answer(Message::vdm_nak_unchecked(
        vdm.svid,
        vdm.command,
        version,
        sender,
        revision,
    ))
}

/// The answer to a Get_Manufacturer_Info (Table 6.56) whose data block is
/// `request`: the port's VID, PID and `manufacturer` string for target 0
/// (Port/Cable Plug), the "Not Supported" answer (Table 6.57) for any other
/// target.
pub(crate) fn manufacturer_info(
    request: &[u8],
    identity: &Identity,
    manufacturer: &Vec<u8, MAX_MANUFACTURER_STRING>,
) -> ManufacturerInfo {
    if ManufacturerInfoTarget::parse(request).target != 0 {
        return ManufacturerInfo::not_supported();
    }
    ManufacturerInfo {
        vid: identity.vid,
        pid: identity.pid,
        string: manufacturer.clone(),
    }
}

/// What is wrong with the VID and PID of a config's `Identity` (6.1.5).
pub(crate) enum IdentityError {
    /// VID 0, which no vendor has.
    Vid,
    /// VID 0xFFFF, a vendor without a VID, with a PID other than 0.
    PidWithoutVid,
}

/// Checks the VID and PID of `identity` (6.1.5).
pub(crate) fn validate_identity(identity: &Identity) -> Result<(), IdentityError> {
    if identity.vid == 0 {
        return Err(IdentityError::Vid);
    }
    if identity.vid == NO_VID && identity.pid != 0 {
        return Err(IdentityError::PidWithoutVid);
    }
    Ok(())
}

/// Whether `message` belongs inside an AMS and never starts one: in Ready it
/// is a Protocol Error (9.2.5), not a message to answer Not_Supported.
pub(crate) fn out_of_place(message: &Message) -> bool {
    [
        ControlType::Accept,
        ControlType::Reject,
        ControlType::PsRdy,
        ControlType::Wait,
    ]
    .iter()
    .any(|&kind| message.is(kind))
}
