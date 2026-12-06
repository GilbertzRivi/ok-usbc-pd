//! The batteries of a product with a source or sink port: what downstream
//! says of them (`SourceLink::set_battery`, `SinkLink::set_battery`) and what
//! the engines answer from it: Battery_Capabilities (6.5.6, Table 6.55),
//! Battery_Status (6.4.4, Table 6.24), Manufacturer_Info of a battery (6.5.8,
//! Table 6.56), the battery counts of the extended capabilities, and the Alert
//! of a Battery Status Change (6.4.5, Table 6.25).
//!
//! A product without batteries never calls `set_battery`: the engines then
//! answer the battery messages with Not_Supported, as before.

use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::RawMutex;

use crate::message::Message;
use crate::message::blocks::{
    BatteryCapabilities, BatteryRef, ManufacturerInfo, ManufacturerInfoTarget,
};
use crate::message::header::{DataType, ExtendedType, Sender, SpecRevision};
use crate::message::objects::{Alert, BatteryStatus, ChargingStatus, UNKNOWN_CAPACITY, alert};
use crate::spec::NO_VID;

/// Battery references: 0 to 3 fixed batteries, 4 to 7 hot swappable slots
/// (Table 6.53).
pub const BATTERY_SLOTS: usize = 8;
/// The first hot swappable slot.
const FIRST_HOT_SWAPPABLE: usize = 4;
/// Manufacturer Info Target of a battery (Table 6.56).
const TARGET_BATTERY: u8 = 1;
/// Battery Type bit 0 of the BCDB: the reference names no battery (Table
/// 6.55).
const INVALID_BATTERY_REFERENCE: u8 = 1;

/// One battery as downstream reports it. Capacities are in 0.1 Wh; `None`
/// is unknown (0xFFFF on the wire).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Battery {
    /// The VID of the battery's manufacturer, 0xFFFF without one (6.1.5).
    pub vid: u16,
    /// The battery's PID, 0 with the VID 0xFFFF.
    pub pid: u16,
    /// Battery Design Capacity.
    pub design_capacity: Option<u16>,
    /// Battery Last Full Charge Capacity.
    pub last_full_charge_capacity: Option<u16>,
    /// Battery Present Capacity, the state of charge.
    pub present_capacity: Option<u16>,
    /// Charging, discharging or idle.
    pub charging: ChargingStatus,
}

/// A battery slot: `None` is not there (an invalid reference), `Some(None)`
/// a hot swappable slot without a battery.
type Slot = Option<Option<Battery>>;

/// The batteries downstream declared, and the ones whose status changed
/// since the last Alert.
#[derive(Clone, Copy)]
pub(crate) struct Batteries {
    /// Each battery reference.
    slots: [Slot; BATTERY_SLOTS],
    /// One bit per reference whose battery changed between charging,
    /// discharging and idle, came or went, since `take_changes`.
    changed: u8,
}

impl Batteries {
    /// No battery declared.
    const NONE: Batteries = Batteries {
        slots: [None; BATTERY_SLOTS],
        changed: 0,
    };

    /// Whether any battery or slot was declared.
    pub(crate) fn any(&self) -> bool {
        self.slots.iter().any(Option::is_some)
    }

    /// The slot `reference` names, `None` for one not declared.
    fn slot(&self, reference: BatteryRef) -> Slot {
        self.slots.get(usize::from(reference.0)).copied().flatten()
    }

    /// The Battery Capability Data Block for `reference` (Table 6.55): the
    /// battery's, a slot without a battery has design capacity 0, an
    /// undeclared reference sets Invalid Battery Reference.
    pub(crate) fn capabilities(&self, reference: BatteryRef) -> BatteryCapabilities {
        let capacity = |value: Option<u16>| value.unwrap_or(UNKNOWN_CAPACITY);
        match self.slot(reference) {
            Some(Some(battery)) => BatteryCapabilities {
                vid: battery.vid,
                pid: battery.pid,
                design_capacity: capacity(battery.design_capacity),
                last_full_charge_capacity: capacity(battery.last_full_charge_capacity),
                battery_type: 0,
            },
            slot => BatteryCapabilities {
                vid: NO_VID,
                pid: 0,
                design_capacity: 0,
                last_full_charge_capacity: 0,
                battery_type: if slot.is_none() {
                    INVALID_BATTERY_REFERENCE
                } else {
                    0
                },
            },
        }
    }

    /// The BSDO for `reference` (Table 6.24): present with its charge, a slot
    /// without a battery not present, an undeclared reference Invalid
    /// Battery Reference.
    pub(crate) fn status(&self, reference: BatteryRef) -> BatteryStatus {
        let none = BatteryStatus {
            present_capacity: None,
            invalid_battery_reference: false,
            present: false,
            charging: None,
        };
        match self.slot(reference) {
            Some(Some(battery)) => BatteryStatus {
                present_capacity: battery.present_capacity,
                present: true,
                charging: Some(battery.charging),
                ..none
            },
            Some(None) => none,
            None => BatteryStatus {
                invalid_battery_reference: true,
                ..none
            },
        }
    }

    /// The answer to a Get_Manufacturer_Info for a battery (target 1, Table
    /// 6.56): its VID and PID, or "Not Supported" for a reference without a
    /// battery. Returns `None` if `request` is not about a battery or no
    /// battery was declared.
    pub(crate) fn manufacturer_info(&self, request: &[u8]) -> Option<ManufacturerInfo> {
        let target = ManufacturerInfoTarget::parse(request);
        if target.target != TARGET_BATTERY || !self.any() {
            return None;
        }
        Some(match self.slot(BatteryRef(target.battery)) {
            Some(Some(battery)) => ManufacturerInfo {
                vid: battery.vid,
                pid: battery.pid,
                string: heapless::Vec::new(),
            },
            _ => ManufacturerInfo::not_supported(),
        })
    }

    /// The answer to Get_Battery_Cap (Battery_Capabilities, 6.5.6) or
    /// Get_Battery_Status (Battery_Status, 6.4.4) `request`. Returns `None`
    /// for another message, or if no battery was declared: the engine answers
    /// Not_Supported then.
    pub(crate) fn answer(
        &self,
        request: &Message,
        sender: Sender,
        revision: SpecRevision,
    ) -> Option<Message> {
        if !self.any() {
            return None;
        }
        let reference = BatteryRef::parse(request.extended_data().unwrap_or(&[]));
        if request.is(ExtendedType::GetBatteryCap) {
            let block = self.capabilities(reference);
            return Some(Message::of_block_unchecked(&block, sender, revision));
        }
        if request.is(ExtendedType::GetBatteryStatus) {
            let bsdo = self.status(reference).bits();
            return Some(Message::data_unchecked(
                DataType::BatteryStatus,
                sender,
                revision,
                &[bsdo],
            ));
        }
        None
    }

    /// The Number of Batteries/Battery Slots byte of the SCEDB (Table 6.50)
    /// and the Battery Info of the SKEDB (Table 6.61): the fixed batteries in
    /// bits 3..0, the hot swappable slots in bits 7..4.
    pub(crate) fn counts(&self) -> u8 {
        let (fixed, hot) = self.slots.split_at(FIRST_HOT_SWAPPABLE);
        let count = |slots: &[Slot]| slots.iter().filter(|slot| slot.is_some()).count() as u8;
        count(hot) << 4 | count(fixed)
    }

    /// The batteries whose status changed since the last call, for the
    /// Alert's Fixed Batteries (bits 3..0) and Hot Swappable Batteries (bits
    /// 7..4); they count as reported.
    pub(crate) fn take_changes(&mut self) -> u8 {
        core::mem::take(&mut self.changed)
    }

    /// Sets the slot `reference`; a change of presence or charging status
    /// marks it for the next Alert.
    fn set(&mut self, reference: BatteryRef, battery: Option<Battery>) {
        let Some(slot) = self.slots.get_mut(usize::from(reference.0)) else {
            return;
        };
        let status = |slot: &Slot| slot.flatten().map(|battery| battery.charging);
        let changed = status(slot) != status(&Some(battery));
        // A slot declared for the first time is no change of status.
        if slot.is_some() && changed {
            self.changed |= 1 << reference.0;
        }
        *slot = Some(battery);
    }
}

/// The Alert of a Battery Status Change for the batteries in `changes`
/// (`Batteries::take_changes`, Table 6.25).
pub(crate) const fn alert(changes: u8) -> Alert {
    Alert {
        type_of_alert: alert::BATTERY_STATUS_CHANGE,
        fixed_batteries: changes & 0x0F,
        hot_swappable_batteries: changes >> 4,
        extended_alert_type: 0,
    }
}

/// What downstream told the engine about its batteries, shared through the
/// engine's link.
pub(crate) struct BatteryCell<M: RawMutex> {
    /// The batteries.
    batteries: Mutex<M, RefCell<Batteries>>,
}

impl<M: RawMutex> BatteryCell<M> {
    /// No battery declared.
    pub(crate) const fn new() -> Self {
        BatteryCell {
            batteries: Mutex::new(RefCell::new(Batteries::NONE)),
        }
    }

    /// Sets the battery at `reference`, `None` for a hot swappable slot
    /// without one. Returns `false` for a reference past 7.
    pub(crate) fn set(&self, reference: BatteryRef, battery: Option<Battery>) -> bool {
        if !reference.is_valid() {
            return false;
        }
        self.batteries
            .lock(|batteries| batteries.borrow_mut().set(reference, battery));
        true
    }

    /// A copy of the batteries.
    pub(crate) fn get(&self) -> Batteries {
        self.batteries.lock(|batteries| *batteries.borrow())
    }

    /// The batteries whose status changed since the last call
    /// (`Batteries::take_changes`).
    pub(crate) fn take_changes(&self) -> u8 {
        self.batteries
            .lock(|batteries| batteries.borrow_mut().take_changes())
    }
}
