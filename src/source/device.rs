//! What the source asks a PD 3.x sink after the first contract, and what it
//! learns from the answers.
//!
//! The questions are Discover Identity, Get_Manufacturer_Info (6.5.7, Table
//! 6.56), Get_Sink_Cap, Get_Sink_Cap_Extended, Get_Battery_Cap (Table 6.53),
//! Get_Battery_Status (Table 6.54) and Get_Status; the answers are read from
//! the ID Header and Product VDOs (Tables 6.34 and 6.39), Manufacturer_Info
//! (Table 6.57), Sink_Capabilities, the Sink Capabilities Extended Data
//! Block, the Battery Capability Data Block (Table 6.55), the Battery Status
//! Data Object (Table 6.24) and the Status Data Block (Table 6.51).
//!
//! Gated by the `source` feature. `DeviceInfo` is always public; the query
//! round itself (`Query`, `DeviceQueries`, `Reply`, `apply_reply`) is
//! public with `raw`.

use embassy_time::{Duration, Instant};

use super::config::Queries;
use crate::message::MAX_OBJECTS;
use crate::message::Message;
use crate::message::blocks::{
    BatteryCapabilities, MAX_MANUFACTURER_STRING, ManufacturerInfo, NOT_SUPPORTED,
    SinkCapabilitiesExtended, Status,
};
use crate::message::extended::Chunks;
use crate::message::header::{DataType, ExtendedType};
use crate::message::objects::{BatteryStatus, ChargingStatus, UNKNOWN_CAPACITY};
use crate::message::vdm::{Command, CommandType, PD_SID, VdmHeader};
use crate::message::vdo::{IdHeader, ProductVdo};
use crate::spec::NO_VID;

/// Battery_Status is asked again this often while in a contract.
const DEVICE_POLL: Duration = Duration::from_secs(10);

/// The byte of SPR Sink Operational PDP in the SKEDB (Table 6.61). A PD 3.0
/// sink sends a block that ends after the SPR fields, so the block is read when
/// it reaches this byte, not only at its full length.
const SPR_OPERATIONAL_PDP_BYTE: usize = 19;

/// What the queries learned about the sink. Every field is `None`, empty or
/// `false` until the sink answered, and stays so when it has nothing to say.
#[derive(Clone, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DeviceInfo {
    /// The USB Vendor ID: bits 15..0 of the ID Header VDO of the Discover
    /// Identity answer (Table 6.34), else the VID of Manufacturer_Info
    /// unless that is 0 or 0xFFFF.
    pub vid: Option<u16>,
    /// The USB Product ID: bits 31..16 of the Product VDO of the Discover
    /// Identity answer (Table 6.39), else the PID of Manufacturer_Info
    /// unless that is 0 (or its VID was ignored).
    pub pid: Option<u16>,
    /// The Manufacturer String of Manufacturer_Info (Table 6.57), as bytes. It
    /// is `None` if it is empty or the sink answered "Not Supported".
    pub manufacturer: Option<heapless::Vec<u8, MAX_MANUFACTURER_STRING>>,
    /// The Battery Design Capacity of Battery_Capabilities (Table 6.55), in 0.1
    /// Wh. It is `None` for 0 (no battery) and 0xFFFF (unknown).
    pub battery_design: Option<u16>,
    /// The Battery Last Full Charge Capacity of Battery_Capabilities (Table
    /// 6.55), in 0.1 Wh. It is `None` for 0 (no battery) and 0xFFFF (unknown).
    pub battery_full: Option<u16>,
    /// The Battery Present Capacity of Battery_Status (Table 6.24), in 0.1 Wh.
    /// It is `None` if the battery is not present or the capacity is unknown
    /// (0xFFFF).
    pub battery_present: Option<u16>,
    /// The charging state of Battery_Status (Table 6.24). It is `None` if the
    /// battery is not present, or for the invalid code 0b11.
    pub battery_charging: Option<ChargingStatus>,
    /// The Internal Temp of the Status Data Block (Table 6.51), in degrees C.
    /// It is `None` if the sink does not support it (0) or reports below 2
    /// degrees C (1).
    pub temperature: Option<u8>,
    /// The PDOs of the sink's Sink_Capabilities message, as they came.
    pub sink_caps: heapless::Vec<u32, MAX_OBJECTS>,
    /// The SPR Sink Operational PDP of Sink_Capabilities_Extended (Table
    /// 6.61, byte 19), in W, as the sink sent it.
    pub sink_pdp: Option<u8>,
    /// `true` when every query of the first round was answered or timed out.
    pub queried: bool,
}

/// A question to the sink in the first round after the contract.
///
/// The questions go in the order of the variants; Get_Battery_Status only
/// when the Battery_Capabilities answer showed a battery. Everything but
/// Discover Identity is optional in the spec, so a timeout or Not_Supported
/// just moves on.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Query {
    /// Discover Identity (Structured VDM request to the sink).
    Identity,
    /// Get_Manufacturer_Info for target 0, the port.
    Manufacturer,
    /// Get_Sink_Cap.
    SinkCap,
    /// Get_Sink_Cap_Extended.
    SinkCapExt,
    /// Get_Battery_Cap for battery 0.
    BatteryCap,
    /// Get_Battery_Status for battery 0.
    BatteryStatus,
    /// Get_Status.
    Status,
}

impl Query {
    /// The questions of the first round, in the order they are asked.
    const ORDER: [Query; 7] = [
        Query::Identity,
        Query::Manufacturer,
        Query::SinkCap,
        Query::SinkCapExt,
        Query::BatteryCap,
        Query::BatteryStatus,
        Query::Status,
    ];

    /// Whether `queries` has this question on; the two battery questions
    /// share one switch.
    const fn enabled(self, queries: &Queries) -> bool {
        match self {
            Query::Identity => queries.identity,
            Query::Manufacturer => queries.manufacturer,
            Query::SinkCap => queries.sink_capabilities,
            Query::SinkCapExt => queries.sink_capabilities_extended,
            Query::BatteryCap | Query::BatteryStatus => queries.battery,
            Query::Status => queries.status,
        }
    }
}

/// Which question is next, and when the last one was asked.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DeviceQueries {
    /// The question to ask next. It is `None` if none is waiting.
    pub pending: Option<Query>,
    /// When the engine last asked a question; the Battery_Status poll counts
    /// from here.
    pub asked_at: Option<Instant>,
    /// The sink reported a battery in Battery_Capabilities (a Design
    /// Capacity other than 0). `false` until then.
    pub has_battery: bool,
    /// The questions the config allows; the others are skipped.
    enabled: Queries,
}

impl DeviceQueries {
    /// Makes a `DeviceQueries` with no question pending, for the questions
    /// `enabled` allows.
    pub const fn new(enabled: Queries) -> Self {
        DeviceQueries {
            pending: None,
            asked_at: None,
            has_battery: false,
            enabled,
        }
    }

    /// Makes the first enabled question pending. A PD 2.0 sink is not asked
    /// anything.
    pub fn start(&mut self, pd3: bool) {
        if pd3 {
            self.pending = self.first_from(0);
        }
    }

    /// The question to ask at `now`: the pending one, else Battery_Status when
    /// the sink has a battery, the battery questions are enabled and the last
    /// question was 10 s or more ago. Returns `None` otherwise.
    pub fn due(&self, now: Instant) -> Option<Query> {
        self.pending.or_else(|| {
            let poll = self.has_battery
                && self.enabled.battery
                && self
                    .asked_at
                    .is_some_and(|at| now.saturating_duration_since(at) >= DEVICE_POLL);
            poll.then_some(Query::BatteryStatus)
        })
    }

    /// The enabled question that follows `query` in the order of `Query`.
    /// Returns `None` after the last one. Without a battery its status is
    /// skipped.
    pub fn after(&self, query: Query) -> Option<Query> {
        let next = if query == Query::BatteryCap && !self.has_battery {
            Query::BatteryStatus
        } else {
            query
        };
        let index = Query::ORDER.iter().position(|&q| q == next)?;
        self.first_from(index + 1)
    }

    /// The first enabled question at position `index` or later in
    /// `Query::ORDER`. Returns `None` if there is none.
    fn first_from(&self, index: usize) -> Option<Query> {
        Query::ORDER[index.min(Query::ORDER.len())..]
            .iter()
            .copied()
            .find(|query| query.enabled(&self.enabled))
    }
}

/// An answer from the sink: one message, or the data block of a chunked
/// answer put together from its chunks.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Reply {
    /// The message that came: the whole answer, or the first chunk of a
    /// chunked one.
    pub message: Message,
    /// The chunks fetched for a chunked answer. It is `None` if the answer was
    /// a single message.
    pub chunks: Option<Chunks>,
}

impl Reply {
    /// The data block of the answer, from its chunks or its single message.
    /// Returns `None` for a chunked answer the sink did not finish.
    pub fn extended_data(&self) -> Option<&[u8]> {
        match &self.chunks {
            Some(chunks) => chunks.is_complete().then(|| chunks.data()),
            None => self.message.extended_data(),
        }
    }
}

/// Takes what the sink's reply to `query` says into `device`. A reply of
/// another type, or one too short for the fields read, changes nothing. The
/// reply to `Query::BatteryCap` also sets `queries.has_battery`.
pub fn apply_reply(
    query: Query,
    reply: &Reply,
    device: &mut DeviceInfo,
    queries: &mut DeviceQueries,
) {
    let message = &reply.message;
    match query {
        Query::Identity => {
            let Some(VdmHeader::Structured(vdm)) = message.vdm_header() else {
                return;
            };
            let ack = vdm.svid == PD_SID
                && vdm.command_type == CommandType::Ack
                && vdm.command == Command::DiscoverIdentity;
            if let (true, Some(id_header)) = (ack, message.object(1)) {
                device.vid = Some(IdHeader::from_bits(id_header).vid);
                device.pid = message
                    .object(3)
                    .map(|product| ProductVdo::from_bits(product).pid);
            }
        }
        Query::Manufacturer if message.is(ExtendedType::ManufacturerInfo) => {
            let Some(data) = reply
                .extended_data()
                .filter(|data| data.len() >= ManufacturerInfo::IDS_LEN)
            else {
                return;
            };
            let info = ManufacturerInfo::parse(data);
            // A sink without the string answers VID 0xFFFF, PID 0 and the
            // literal "Not Supported" (Table 6.57); some phones keep their real
            // VID there. Neither is a name to show.
            if info.vid != NO_VID && info.vid != 0 {
                device.vid = device.vid.or(Some(info.vid));
                device.pid = device.pid.or((info.pid != 0).then_some(info.pid));
            }
            if !info.string.is_empty() && info.string != NOT_SUPPORTED {
                device.manufacturer = Some(info.string);
            }
        }
        Query::SinkCap if message.is(DataType::SinkCapabilities) => {
            device.sink_caps = message.objects().collect();
        }
        Query::SinkCapExt if message.is(ExtendedType::SinkCapabilitiesExtended) => {
            if let Some(data) = reply
                .extended_data()
                .filter(|data| data.len() > SPR_OPERATIONAL_PDP_BYTE)
            {
                device.sink_pdp = Some(SinkCapabilitiesExtended::parse(data).spr_operational_pdp);
            }
        }
        Query::BatteryCap if message.is(ExtendedType::BatteryCapabilities) => {
            let Some(data) = reply
                .extended_data()
                .filter(|data| data.len() >= BatteryCapabilities::LEN)
            else {
                return;
            };
            let battery = BatteryCapabilities::parse(data);
            let known =
                |capacity: u16| (capacity != 0 && capacity != UNKNOWN_CAPACITY).then_some(capacity);
            // 0: no battery at this reference.
            queries.has_battery = battery.design_capacity != 0;
            device.battery_design = known(battery.design_capacity);
            device.battery_full = known(battery.last_full_charge_capacity);
        }
        Query::BatteryStatus if message.is(DataType::BatteryStatus) => {
            let Some(bsdo) = message.object(0) else {
                return;
            };
            let battery = BatteryStatus::from_bits(bsdo);
            device.battery_present = battery.present_capacity.filter(|_| battery.present);
            device.battery_charging = battery.charging;
        }
        Query::Status if message.is(ExtendedType::Status) => {
            if let Some(data) = reply.extended_data().filter(|data| !data.is_empty()) {
                device.temperature = Status::parse(data).temperature();
            }
        }
        _ => {}
    }
}
