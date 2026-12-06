//! The VDOs of the PD SID's Structured VDMs (6.4.12.3, 6.4.12.4):
//! `DiscoveredIdentity` with the ID Header (Table 6.34), Cert Stat (Table
//! 6.38), Product (Table 6.39), UFP (Table 6.40), DFP (Table 6.41), Passive
//! Cable (Table 6.42), Active Cable (Tables 6.43, 6.44) and VPD (Table 6.45)
//! VDOs, and the Discover SVIDs Responder VDO (Table 6.46). Mode VDOs belong to
//! their SVID's own spec and stay as their bits.
//!
//! Always available, like the rest of the message layer: no feature gate.

use heapless::Vec;

use super::header::{DataType, MessageType};
use super::vdm::{Command, CommandType, PD_SID, VdmHeader};
use super::{Message, field, flag, put, put_capped};
use crate::codec::frame::Sop;
use crate::spec::{DEFAULT_CURRENT, MAX_CURRENT};
use crate::units::Milliamps;

/// The Object Position that makes Exit Mode leave every Active Mode (6.4.12.7).
pub const EXIT_ALL_MODES: u8 = 0b111;
/// The most SVIDs a Discover SVIDs ACK carries: 12, in the 6 VDOs of two SVIDs
/// each that fit after the VDM Header.
pub const MAX_SVIDS: usize = 12;
/// What a cable carries when its Cable VDO does not rate it: 3 A, as for the
/// invalid codes of VBUS Current Handling (Table 6.42), and for an active
/// cable without VBUS Through Cable (Table 6.43).
pub(crate) const DEFAULT_CABLE_CURRENT: Milliamps = DEFAULT_CURRENT;

/// A Discover Identity ACK (6.4.12.3).
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DiscoveredIdentity {
    /// The ID Header VDO (Table 6.34), the first VDO after the VDM Header.
    pub id_header: IdHeader,
    /// Cert Stat VDO (Table 6.38): the XID, 0 without one.
    pub xid: u32,
    /// The Product VDO (Table 6.39).
    pub product: ProductVdo,
    /// The Product Type VDOs, which follow the Product VDO.
    pub product_type_vdos: ProductTypeVdos,
}

impl DiscoveredIdentity {
    /// Reads the VDOs after the Product VDO against the product types of the ID
    /// Header: UFP and DFP from SOP, cable plug or VPD from SOP'
    /// (`cable_plug`). A set of VDOs that does not fit them is `Unknown`.
    fn product_type_vdos(id_header: IdHeader, cable_plug: bool, vdos: &[u32]) -> ProductTypeVdos {
        let ufp = !cable_plug
            && matches!(
                id_header.ufp_product_type(),
                UfpProductType::Hub | UfpProductType::Peripheral
            );
        let dfp = !cable_plug
            && matches!(
                id_header.dfp_product_type,
                DfpProductType::Hub | DfpProductType::Host | DfpProductType::PowerBrick
            );
        let found = match (cable_plug, vdos) {
            (true, [vdo]) => match id_header.cable_plug_product_type() {
                CablePlugProductType::PassiveCable => Some(ProductTypeVdos::PassiveCable(
                    PassiveCableVdo::from_bits(*vdo),
                )),
                CablePlugProductType::Vpd => Some(ProductTypeVdos::Vpd(VpdVdo::from_bits(*vdo))),
                _ => None,
            },
            (true, [vdo1, vdo2])
                if id_header.cable_plug_product_type() == CablePlugProductType::ActiveCable =>
            {
                Some(ProductTypeVdos::ActiveCable(
                    ActiveCableVdo1::from_bits(*vdo1),
                    ActiveCableVdo2::from_bits(*vdo2),
                ))
            }
            (false, []) if !ufp && !dfp => Some(ProductTypeVdos::None),
            (false, [vdo]) if ufp && !dfp => Some(ProductTypeVdos::Ufp(UfpVdo::from_bits(*vdo))),
            (false, [vdo]) if dfp && !ufp => Some(ProductTypeVdos::Dfp(DfpVdo::from_bits(*vdo))),
            (false, [ufp_vdo, _pad, dfp_vdo]) if ufp && dfp => Some(ProductTypeVdos::Drd(
                UfpVdo::from_bits(*ufp_vdo),
                DfpVdo::from_bits(*dfp_vdo),
            )),
            (true, [])
                if id_header.cable_plug_product_type() == CablePlugProductType::NotCablePlug =>
            {
                Some(ProductTypeVdos::None)
            }
            _ => None,
        };
        found.unwrap_or_else(|| ProductTypeVdos::Unknown(Vec::from_slice(vdos).unwrap_or_default()))
    }

    /// The cable's capabilities, for an identity received on SOP' or SOP''.
    /// Returns `None` for anything but a passive or an active cable with its
    /// VDOs.
    pub fn cable(&self) -> Option<CableCapabilities> {
        match self.product_type_vdos {
            ProductTypeVdos::PassiveCable(vdo) => Some(CableCapabilities {
                active: false,
                current: vdo.vbus_current,
                max_vbus_50v: vdo.max_vbus_50v,
                epr_capable: vdo.epr_capable,
                vbus_through_cable: true,
                sop_double_prime: false,
                max_operating_temperature: None,
                shutdown_temperature: None,
            }),
            ProductTypeVdos::ActiveCable(vdo1, vdo2) => Some(CableCapabilities {
                active: true,
                current: if vdo1.vbus_through_cable {
                    vdo1.vbus_current
                } else {
                    DEFAULT_CABLE_CURRENT
                },
                max_vbus_50v: vdo1.max_vbus_50v,
                epr_capable: vdo1.epr_capable,
                vbus_through_cable: vdo1.vbus_through_cable,
                sop_double_prime: vdo1.sop_double_prime,
                max_operating_temperature: Some(vdo2.max_operating_temperature),
                shutdown_temperature: Some(vdo2.shutdown_temperature),
            }),
            _ => None,
        }
    }
}

/// The Product Type VDOs after the Product VDO (Figure 6.5), read by the
/// product types of the ID Header: UFP and DFP from SOP, cable plug or VPD
/// from SOP'. `Unknown` keeps what does not fit the ID Header.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ProductTypeVdos {
    /// No Product Type VDO.
    None,
    /// A UFP VDO (Table 6.40).
    Ufp(UfpVdo),
    /// A DFP VDO (Table 6.41).
    Dfp(DfpVdo),
    /// A DRD: UFP VDO, a pad of zeros, DFP VDO.
    Drd(UfpVdo, DfpVdo),
    /// A Passive Cable VDO (Table 6.42).
    PassiveCable(PassiveCableVdo),
    /// Active Cable VDO1 and VDO2 (Tables 6.43, 6.44); an active cable plug
    /// sends both. One that sends VDO1 alone is `Unknown`.
    ActiveCable(ActiveCableVdo1, ActiveCableVdo2),
    /// A VPD VDO (Table 6.45).
    Vpd(VpdVdo),
    /// The VDOs after the Product VDO, as received, when they do not fit
    /// the product types of the ID Header.
    Unknown(Vec<u32, 3>),
}

/// A cable plug as the VCONN source needs it, from the Discover Identity
/// ACK on SOP': a passive cable (Table 6.42) or an active one (Tables 6.43,
/// 6.44).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CableCapabilities {
    /// An active cable (Product Type 0b100), else a passive one (0b011).
    pub active: bool,
    /// VBUS Current Handling Capability: 3 A or 5 A. An active cable without
    /// VBUS Through Cable reads as 3 A, the current the Type-C default
    /// allows (Table 6.43: the field is to be ignored then).
    pub current: Milliamps,
    /// Maximum VBUS Voltage is 50 V (0b11).
    pub max_vbus_50v: bool,
    /// EPR Capable (bit 17).
    pub epr_capable: bool,
    /// VBUS Through Cable (Table 6.43 bit 4); always `true` for a passive
    /// cable.
    pub vbus_through_cable: bool,
    /// SOP'' Controller Present (Table 6.43 bit 3): the far plug answers on
    /// SOP''. Never for a passive cable.
    pub sop_double_prime: bool,
    /// Maximum Operating Temperature of an active cable, in degrees C
    /// (Table 6.44 bits 31..24). It is `None` for a passive cable.
    pub max_operating_temperature: Option<u8>,
    /// Shutdown Temperature of an active cable, in degrees C (Table 6.44
    /// bits 23..16). It is `None` for a passive cable.
    pub shutdown_temperature: Option<u8>,
}

impl CableCapabilities {
    /// Whether the cable is an EPR cable (7.30.1 step 6): Maximum VBUS Voltage
    /// 50 V, VBUS Current Handling 5 A and EPR Capable set; an active one also
    /// VBUS Through Cable.
    pub const fn epr(&self) -> bool {
        self.max_vbus_50v
            && self.current.0 >= MAX_CURRENT.0
            && self.epr_capable
            && self.vbus_through_cable
    }
}

/// The ID Header VDO (6.4.12.3.1, Table 6.34). Reserved bits 20..16 are not
/// kept.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct IdHeader {
    /// Communications Capable as USB Host, bit 31.
    pub usb_host: bool,
    /// Communications Capable as USB Device, bit 30.
    pub usb_device: bool,
    /// Bits 29..27: a UFP's type from SOP, a cable plug's or VPD's from SOP'.
    pub product_type: u8,
    /// Modal Operation Supported, bit 26.
    pub modal_operation: bool,
    /// Product Type (DFP), bits 25..23.
    ///
    /// Reserved from SOP'.
    pub dfp_product_type: DfpProductType,
    /// Connector Type, bits 22..21.
    pub connector: ConnectorType,
    /// USB Vendor ID, bits 15..0.
    pub vid: u16,
}

impl IdHeader {
    /// Reads the ID Header VDO from its 32 bits.
    pub const fn from_bits(bits: u32) -> Self {
        IdHeader {
            usb_host: flag(bits, 31),
            usb_device: flag(bits, 30),
            product_type: field(bits, 27, 3) as u8,
            modal_operation: flag(bits, 26),
            dfp_product_type: DfpProductType::from_code(field(bits, 23, 3) as u8),
            connector: ConnectorType::from_code(field(bits, 21, 2) as u8),
            vid: field(bits, 0, 16) as u16,
        }
    }

    /// The 32 bits of the VDO. The reserved bits are 0.
    pub const fn bits(self) -> u32 {
        put(self.usb_host as u32, 31, 1)
            | put(self.usb_device as u32, 30, 1)
            | put(self.product_type as u32, 27, 3)
            | put(self.modal_operation as u32, 26, 1)
            | put(self.dfp_product_type.code() as u32, 23, 3)
            | put(self.connector.code() as u32, 21, 2)
            | put(self.vid as u32, 0, 16)
    }

    /// `product_type` read as a UFP's Product Type (from SOP).
    pub const fn ufp_product_type(self) -> UfpProductType {
        UfpProductType::from_code(self.product_type)
    }

    /// `product_type` read as a Cable Plug's or VPD's Product Type (from
    /// SOP').
    pub const fn cable_plug_product_type(self) -> CablePlugProductType {
        CablePlugProductType::from_code(self.product_type)
    }
}

/// The Product VDO (Table 6.39).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ProductVdo {
    /// USB Product ID, bits 31..16.
    pub pid: u16,
    /// bcdDevice, the device version, bits 15..0.
    pub bcd_device: u16,
}

impl ProductVdo {
    /// Reads the Product VDO from its 32 bits.
    pub const fn from_bits(bits: u32) -> Self {
        ProductVdo {
            pid: field(bits, 16, 16) as u16,
            bcd_device: field(bits, 0, 16) as u16,
        }
    }

    /// The 32 bits of the VDO.
    pub const fn bits(self) -> u32 {
        put(self.pid as u32, 16, 16) | put(self.bcd_device as u32, 0, 16)
    }
}

/// The UFP VDO (Table 6.40). The VCONN and VBUS fields describe an Alternate
/// Mode Adapter's needs.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct UfpVdo {
    /// UFP VDO Version, bits 31..29, as the raw 3 bits.
    ///
    /// 0b011 is version 1.3.
    pub version: u8,
    /// USB4 Device Capability, bit 27.
    pub usb4: bool,
    /// USB 3.2 Device Capability, bit 26.
    pub usb3_2: bool,
    /// USB 2.0 Device Capability, bits 25..24, as the raw 2 bits.
    ///
    /// 0b00 none, 0b01 billboard only, 0b10 USB 2.0; 0b11 reads as 0b00.
    pub usb2: u8,
    /// VCONN Power, bits 10..8, as the raw 3 bits.
    ///
    /// 0b000 1 W up to 0b110 6 W (Table 6.40).
    pub vconn_power: u8,
    /// VCONN Required, bit 7.
    pub vconn_required: bool,
    /// VBUS Required, bit 6.
    ///
    /// The bit says "VBUS not required" when set.
    pub vbus_required: bool,
    /// No Signal Reconfig. Alternate Mode Support, bit 5: Alternate Modes
    /// that do not reconfigure the signals on the USB Type-C connector.
    pub alt_modes_without_reconfig: bool,
    /// Non-TBT3 Signal Reconfig. Alternate Mode Support, bit 4: Alternate
    /// Modes that reconfigure the signals, except Thunderbolt 3.
    pub alt_modes_with_reconfig: bool,
    /// TBT3 Alternate Mode Support, bit 3.
    pub tbt3_alt_mode: bool,
    /// USB Highest Speed, bits 2..0. The invalid codes 0b101..0b111 come as
    /// `Other`.
    pub highest_speed: UsbSpeed,
}

impl UfpVdo {
    /// Reads the UFP VDO from its 32 bits.
    ///
    /// The reserved bits and the legacy Connector Type (bits 23..22) are
    /// ignored.
    pub const fn from_bits(bits: u32) -> Self {
        let usb2 = field(bits, 24, 2) as u8;
        UfpVdo {
            version: field(bits, 29, 3) as u8,
            usb4: flag(bits, 27),
            usb3_2: flag(bits, 26),
            usb2: if usb2 == 0b11 { 0b00 } else { usb2 },
            vconn_power: field(bits, 8, 3) as u8,
            vconn_required: flag(bits, 7),
            vbus_required: !flag(bits, 6),
            alt_modes_without_reconfig: flag(bits, 5),
            alt_modes_with_reconfig: flag(bits, 4),
            tbt3_alt_mode: flag(bits, 3),
            highest_speed: UsbSpeed::from_code(field(bits, 0, 3) as u8),
        }
    }

    /// The 32 bits of the VDO. The reserved bits and the legacy Connector
    /// Type are 0.
    pub const fn bits(self) -> u32 {
        put(self.version as u32, 29, 3)
            | put(self.usb4 as u32, 27, 1)
            | put(self.usb3_2 as u32, 26, 1)
            | put(self.usb2 as u32, 24, 2)
            | put(self.vconn_power as u32, 8, 3)
            | put(self.vconn_required as u32, 7, 1)
            | put(!self.vbus_required as u32, 6, 1)
            | put(self.alt_modes_without_reconfig as u32, 5, 1)
            | put(self.alt_modes_with_reconfig as u32, 4, 1)
            | put(self.tbt3_alt_mode as u32, 3, 1)
            | put(self.highest_speed.code() as u32, 0, 3)
    }
}

/// The DFP VDO (Table 6.41).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DfpVdo {
    /// DFP VDO Version, bits 31..29, as the raw 3 bits.
    ///
    /// 0b010 is version 1.2.
    pub version: u8,
    /// USB 4 Host Capability, bit 26.
    pub usb4_host: bool,
    /// USB 3.2 Host Capability, bit 25.
    pub usb3_2_host: bool,
    /// USB 2.0 Host Capability, bit 24.
    pub usb2_host: bool,
    /// Port Number, bits 4..0: identifies each USB Type-C DFP on the device.
    pub port_number: u8,
}

impl DfpVdo {
    /// DFP VDO Version 1.2, the `version` of PD 3.2 (Table 6.41).
    pub const VERSION_1_2: u8 = 0b010;

    /// Reads the DFP VDO from its 32 bits.
    ///
    /// The reserved bits and the legacy Connector Type (bits 23..22) are
    /// ignored.
    pub const fn from_bits(bits: u32) -> Self {
        DfpVdo {
            version: field(bits, 29, 3) as u8,
            usb4_host: flag(bits, 26),
            usb3_2_host: flag(bits, 25),
            usb2_host: flag(bits, 24),
            port_number: field(bits, 0, 5) as u8,
        }
    }

    /// The 32 bits of the VDO. The reserved bits and the legacy Connector
    /// Type are 0.
    pub const fn bits(self) -> u32 {
        put(self.version as u32, 29, 3)
            | put(self.usb4_host as u32, 26, 1)
            | put(self.usb3_2_host as u32, 25, 1)
            | put(self.usb2_host as u32, 24, 1)
            | put(self.port_number as u32, 0, 5)
    }
}

/// The Passive Cable VDO (Table 6.42).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PassiveCableVdo {
    /// Hardware Version, bits 31..28, assigned by the VID owner.
    pub hw_version: u8,
    /// Firmware Version, bits 27..24, assigned by the VID owner.
    pub fw_version: u8,
    /// VDO Version, bits 23..21, as the raw 3 bits. 0b000 is version 1.0.
    pub vdo_version: u8,
    /// USB Type-C plug to USB Type-C/Captive, bits 19..18: what is at the
    /// opposite end of the cable.
    pub far_end: CableEnd,
    /// EPR Capable, bit 17: the cable is designed for up to 48 V at 5 A.
    pub epr_capable: bool,
    /// Cable Latency, bits 16..13, as the raw 4 bits.
    ///
    /// 0b0001 under 10 ns (~1 m) up to 0b1000 over 70 ns.
    pub latency: u8,
    /// Cable Termination Type, bits 12..11: `true` for 0b01 (VCONN required),
    /// `false` for 0b00 and for the invalid codes.
    pub vconn_required: bool,
    /// Maximum VBUS Voltage, bits 10..9: `true` for 50 V (0b11), `false` for 20
    /// V (0b00) and for the deprecated codes, which read as 20 V.
    pub max_vbus_50v: bool,
    /// VBUS Current Handling Capability, bits 6..5: 5 A for 0b10, 3 A for
    /// 0b01 and for the invalid codes. [`bits`](Self::bits) writes 5 A for
    /// 5000 mA and more, 3 A for less.
    pub vbus_current: Milliamps,
    /// USB Highest Speed, bits 2..0. The invalid codes 0b101..0b111 come as
    /// `Other`.
    pub highest_speed: UsbSpeed,
}

impl PassiveCableVdo {
    /// Reads the Passive Cable VDO from its 32 bits. The reserved bits are
    /// ignored.
    pub const fn from_bits(bits: u32) -> Self {
        PassiveCableVdo {
            hw_version: field(bits, 28, 4) as u8,
            fw_version: field(bits, 24, 4) as u8,
            vdo_version: field(bits, 21, 3) as u8,
            far_end: CableEnd::from_code(field(bits, 18, 2) as u8),
            epr_capable: flag(bits, 17),
            latency: field(bits, 13, 4) as u8,
            vconn_required: field(bits, 11, 2) == 0b01,
            max_vbus_50v: max_vbus_50v(field(bits, 9, 2)),
            vbus_current: vbus_current(field(bits, 5, 2)),
            highest_speed: UsbSpeed::from_code(field(bits, 0, 3) as u8),
        }
    }

    /// The 32 bits of the VDO. The reserved bits are 0.
    pub const fn bits(self) -> u32 {
        put(self.hw_version as u32, 28, 4)
            | put(self.fw_version as u32, 24, 4)
            | put(self.vdo_version as u32, 21, 3)
            | put(self.far_end.code() as u32, 18, 2)
            | put(self.epr_capable as u32, 17, 1)
            | put(self.latency as u32, 13, 4)
            | put(self.vconn_required as u32, 11, 2)
            | put(if self.max_vbus_50v { 0b11 } else { 0b00 }, 9, 2)
            | put(vbus_current_code(self.vbus_current), 5, 2)
            | put(self.highest_speed.code() as u32, 0, 3)
    }
}

/// Active Cable VDO1 (Table 6.43).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ActiveCableVdo1 {
    /// Hardware Version, bits 31..28, assigned by the VID owner.
    pub hw_version: u8,
    /// Firmware Version, bits 27..24, assigned by the VID owner.
    pub fw_version: u8,
    /// VDO Version, bits 23..21, as the raw 3 bits. 0b011 is version 1.3.
    pub vdo_version: u8,
    /// USB Type-C plug to USB Type-C/Captive, bits 19..18: what is at the
    /// opposite end of the cable.
    pub far_end: CableEnd,
    /// EPR Capable, bit 17: the cable is designed for up to 48 V at 5 A.
    pub epr_capable: bool,
    /// Cable Latency, bits 16..13, as the raw 4 bits.
    ///
    /// 0b0001 to 0b0111 as for a passive cable (under 10 ns up to 60-70 ns);
    /// 0b1000 to 0b1010 are 1000 ns to 3000 ns (~100 m to ~300 m), where a
    /// passive cable's 0b1000 means over 70 ns.
    pub latency: u8,
    /// Cable Termination Type, bits 12..11: `true` for 0b11 (both ends active),
    /// `false` for 0b10 (one end active) and for the invalid codes.
    /// [`bits`](Self::bits) writes 0b11 or 0b10.
    pub both_ends_active: bool,
    /// Maximum VBUS Voltage, bits 10..9: `true` for 50 V (0b11), `false` for 20
    /// V (0b00) and for the deprecated codes, which read as 20 V.
    pub max_vbus_50v: bool,
    /// SBU Supported, bit 8.
    ///
    /// The bit says "not supported" when set.
    pub sbu_supported: bool,
    /// SBU Type, bit 7: `true` when the SBUs are active. The spec says to
    /// ignore it when SBU is not supported.
    pub sbu_active: bool,
    /// VBUS Current Handling Capability, bits 6..5: 5 A for 0b10, 3 A for
    /// 0b01 and for the invalid codes. [`bits`](Self::bits) writes 5 A for
    /// 5000 mA and more, 3 A for less. The spec says to ignore it when VBUS
    /// Through Cable is 0.
    pub vbus_current: Milliamps,
    /// VBUS Through Cable, bit 4: the cable has an end-to-end VBUS wire.
    pub vbus_through_cable: bool,
    /// SOP'' Controller Present, bit 3.
    pub sop_double_prime: bool,
    /// USB Highest Speed, bits 2..0. The invalid codes 0b101..0b111 come as
    /// `Other`.
    pub highest_speed: UsbSpeed,
}

impl ActiveCableVdo1 {
    /// Reads Active Cable VDO1 from its 32 bits. The reserved bit 20 is
    /// ignored.
    pub const fn from_bits(bits: u32) -> Self {
        ActiveCableVdo1 {
            hw_version: field(bits, 28, 4) as u8,
            fw_version: field(bits, 24, 4) as u8,
            vdo_version: field(bits, 21, 3) as u8,
            far_end: CableEnd::from_code(field(bits, 18, 2) as u8),
            epr_capable: flag(bits, 17),
            latency: field(bits, 13, 4) as u8,
            both_ends_active: field(bits, 11, 2) == 0b11,
            max_vbus_50v: max_vbus_50v(field(bits, 9, 2)),
            sbu_supported: !flag(bits, 8),
            sbu_active: flag(bits, 7),
            vbus_current: vbus_current(field(bits, 5, 2)),
            vbus_through_cable: flag(bits, 4),
            sop_double_prime: flag(bits, 3),
            highest_speed: UsbSpeed::from_code(field(bits, 0, 3) as u8),
        }
    }

    /// The 32 bits of the VDO. The reserved bit 20 is 0.
    pub const fn bits(self) -> u32 {
        put(self.hw_version as u32, 28, 4)
            | put(self.fw_version as u32, 24, 4)
            | put(self.vdo_version as u32, 21, 3)
            | put(self.far_end.code() as u32, 18, 2)
            | put(self.epr_capable as u32, 17, 1)
            | put(self.latency as u32, 13, 4)
            | put(if self.both_ends_active { 0b11 } else { 0b10 }, 11, 2)
            | put(if self.max_vbus_50v { 0b11 } else { 0b00 }, 9, 2)
            | put(!self.sbu_supported as u32, 8, 1)
            | put(self.sbu_active as u32, 7, 1)
            | put(vbus_current_code(self.vbus_current), 5, 2)
            | put(self.vbus_through_cable as u32, 4, 1)
            | put(self.sop_double_prime as u32, 3, 1)
            | put(self.highest_speed.code() as u32, 0, 3)
    }
}

/// Active Cable VDO2 (Table 6.44). Temperatures in degrees Celsius.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ActiveCableVdo2 {
    /// Maximum Operating Temperature, bits 31..24.
    pub max_operating_temperature: u8,
    /// Shutdown Temperature, bits 23..16.
    pub shutdown_temperature: u8,
    /// U3/CLd Power, bits 14..12, as the raw 3 bits.
    ///
    /// 0b000 over 10 mW down to 0b110 under 50 uW; 0b111 reads as 0b000.
    pub u3_power: u8,
    /// U3 to U0 transition Mode, bit 11: `true` for through U3S, `false` for
    /// direct.
    pub u3_through_u3s: bool,
    /// Physical Connection, bit 10: `true` for optical, `false` for copper.
    pub optical: bool,
    /// Active Element, bit 9: `true` for a re-timer, `false` for a re-driver.
    pub retimer: bool,
    /// USB4 Supported, bit 8.
    ///
    /// The USB4, USB 2.0 and USB 3.2 bits say "not supported" when set.
    pub usb4: bool,
    /// USB 2.0 Hub Hops Consumed, bits 7..6: the number of USB 2.0 hub hops
    /// lost to the transmission time of the cable.
    pub usb2_hub_hops: u8,
    /// USB 2.0 Supported, bit 5, kept the same way as `usb4`.
    pub usb2: bool,
    /// USB 3.2 Supported, bit 4, kept the same way as `usb4`.
    pub usb3_2: bool,
    /// USB Lanes Supported, bit 3: `true` for two lanes, `false` for one.
    pub two_lanes: bool,
    /// Optically Isolated Active Cable, bit 2.
    pub optically_isolated: bool,
    /// USB4 Asymmetric Mode Supported, bit 1.
    pub usb4_asymmetric: bool,
    /// USB Gen, bit 0: `true` for Gen 2 or higher, `false` for Gen 1.
    pub gen2_or_higher: bool,
}

impl ActiveCableVdo2 {
    /// Reads Active Cable VDO2 from its 32 bits. The reserved bit 15 is
    /// ignored.
    pub const fn from_bits(bits: u32) -> Self {
        let u3_power = field(bits, 12, 3) as u8;
        ActiveCableVdo2 {
            max_operating_temperature: field(bits, 24, 8) as u8,
            shutdown_temperature: field(bits, 16, 8) as u8,
            u3_power: if u3_power == 0b111 { 0b000 } else { u3_power },
            u3_through_u3s: flag(bits, 11),
            optical: flag(bits, 10),
            retimer: flag(bits, 9),
            usb4: !flag(bits, 8),
            usb2_hub_hops: field(bits, 6, 2) as u8,
            usb2: !flag(bits, 5),
            usb3_2: !flag(bits, 4),
            two_lanes: flag(bits, 3),
            optically_isolated: flag(bits, 2),
            usb4_asymmetric: flag(bits, 1),
            gen2_or_higher: flag(bits, 0),
        }
    }

    /// The 32 bits of the VDO. The reserved bit 15 is 0.
    pub const fn bits(self) -> u32 {
        put(self.max_operating_temperature as u32, 24, 8)
            | put(self.shutdown_temperature as u32, 16, 8)
            | put(self.u3_power as u32, 12, 3)
            | put(self.u3_through_u3s as u32, 11, 1)
            | put(self.optical as u32, 10, 1)
            | put(self.retimer as u32, 9, 1)
            | put(!self.usb4 as u32, 8, 1)
            | put(self.usb2_hub_hops as u32, 6, 2)
            | put(!self.usb2 as u32, 5, 1)
            | put(!self.usb3_2 as u32, 4, 1)
            | put(self.two_lanes as u32, 3, 1)
            | put(self.optically_isolated as u32, 2, 1)
            | put(self.usb4_asymmetric as u32, 1, 1)
            | put(self.gen2_or_higher as u32, 0, 1)
    }
}

/// The VPD VDO (Table 6.45). The charge-through fields are reserved without
/// charge through; the impedances in milliohms (2 and 1 mOhm steps).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct VpdVdo {
    /// HW Version, bits 31..28, assigned by the VID owner.
    pub hw_version: u8,
    /// Firmware Version, bits 27..24, assigned by the VID owner.
    pub fw_version: u8,
    /// VDO Version, bits 23..21, as the raw 3 bits. 0b000 is version 1.0.
    pub vdo_version: u8,
    /// Charge Through Current Support, bit 14: `true` for 5 A capable, `false`
    /// for 3 A capable.
    pub charge_through_5a: bool,
    /// VBUS Impedance, bits 12..7, in mOhm: the raw field times 2. Values
    /// under 10 mOhm are reserved.
    pub vbus_impedance: u8,
    /// Ground Impedance, bits 6..1, in mOhm. Values under 10 mOhm are
    /// reserved.
    pub ground_impedance: u8,
    /// Charge Through Support, bit 0.
    pub charge_through: bool,
}

impl VpdVdo {
    /// Reads the VPD VDO from its 32 bits.
    ///
    /// The reserved bits are ignored. Maximum VBUS Voltage (bits 16..15) is
    /// not kept: the valid value is 20 V and the other codes are deprecated
    /// and read as 20 V.
    pub const fn from_bits(bits: u32) -> Self {
        VpdVdo {
            hw_version: field(bits, 28, 4) as u8,
            fw_version: field(bits, 24, 4) as u8,
            vdo_version: field(bits, 21, 3) as u8,
            charge_through_5a: flag(bits, 14),
            vbus_impedance: (field(bits, 7, 6) * 2) as u8,
            ground_impedance: field(bits, 1, 6) as u8,
            charge_through: flag(bits, 0),
        }
    }

    /// The 32 bits of the VDO. The reserved bits are 0. An odd
    /// `vbus_impedance` is rounded down to a multiple of 2 mOhm.
    ///
    /// Maximum VBUS Voltage is always 20 V (0b00).
    pub const fn bits(self) -> u32 {
        put(self.hw_version as u32, 28, 4)
            | put(self.fw_version as u32, 24, 4)
            | put(self.vdo_version as u32, 21, 3)
            | put(self.charge_through_5a as u32, 14, 1)
            | put_capped(self.vbus_impedance as u32 / 2, 7, 6)
            | put(self.ground_impedance as u32, 1, 6)
            | put(self.charge_through as u32, 0, 1)
    }
}

/// Reads the Maximum VBUS Voltage of a cable: `true` for 50 V, `false` for 20
/// V; the deprecated codes read as 20 V (Tables 6.42, 6.43). The VPD has no 50
/// V code (Table 6.45).
const fn max_vbus_50v(code: u32) -> bool {
    code == 0b11
}

/// Reads the VBUS Current Handling of a cable: 5 A or 3 A, the invalid codes
/// read as 3 A (Table 6.42).
const fn vbus_current(code: u32) -> Milliamps {
    if code == 0b10 {
        MAX_CURRENT
    } else {
        DEFAULT_CABLE_CURRENT
    }
}

/// The VBUS Current Handling code of a cable that carries `current`: 0b10 for 5
/// A or more, 0b01 for 3 A (Table 6.42).
const fn vbus_current_code(current: Milliamps) -> u32 {
    if current.0 >= MAX_CURRENT.0 {
        0b10
    } else {
        0b01
    }
}

code_enum!(
    /// Product Type (UFP), Table 6.34 bits 29..27 from SOP.
    UfpProductType: 3 bits, Other {
        /// Not a UFP. No UFP VDO follows.
        NotUfp = 0,
        /// PDUSB Hub. A UFP VDO follows.
        Hub = 1,
        /// PDUSB Peripheral, a PDUSB Device other than a Hub. A UFP VDO
        /// follows.
        Peripheral = 2,
        /// PSD, for example a power bank. No UFP VDO follows.
        Psd = 3,
        /// Deprecated: Alternate Mode Adapter.
        Ama = 5,
    }
);

code_enum!(
    /// Product Type (Cable Plug/VPD), the same bits from SOP'.
    CablePlugProductType: 3 bits, Other {
        /// Not a Cable Plug or VPD. No VDO follows.
        NotCablePlug = 0,
        /// Passive Cable. A Passive Cable VDO follows.
        PassiveCable = 3,
        /// Active Cable. Active Cable VDO1 and VDO2 follow.
        ActiveCable = 4,
        /// VCONN Powered USB Device. A VPD VDO follows.
        Vpd = 6,
    }
);

code_enum!(
    /// Product Type (DFP), Table 6.34 bits 25..23.
    DfpProductType: 3 bits, Other {
        /// Not a DFP. No DFP VDO follows.
        NotDfp = 0,
        /// PDUSB Hub. A DFP VDO follows.
        Hub = 1,
        /// PDUSB Host, also a Host with Alternate Modes as an AMC. A
        /// DFP VDO follows.
        Host = 2,
        /// Power Brick. A DFP VDO follows.
        PowerBrick = 3,
        /// Deprecated: Alternate Mode Controller.
        Amc = 4,
    }
);

code_enum!(
    /// The Connector Type of the ID Header (Table 6.34 bits 22..21); 0b00 is
    /// the deprecated "unknown".
    ConnectorType: 2 bits, Other {
        /// USB Type-C Receptacle.
        Receptacle = 2,
        /// USB Type-C Plug.
        Plug = 3,
    }
);

code_enum!(
    /// USB Highest Speed (Tables 6.40, 6.42, 6.43).
    UsbSpeed: 3 bits, Other {
        /// USB 2.0 only, no SuperSpeed support.
        Usb2 = 0,
        /// USB 3 Gen 1.
        Gen1 = 1,
        /// USB 3 or USB4 Gen 2.
        Gen2 = 2,
        /// USB4 Gen 3.
        Gen3 = 3,
        /// USB4 Gen 4.
        Gen4 = 4,
    }
);

code_enum!(
    /// The far end of a cable (Tables 6.42, 6.43 bits 19..18); Type-A and
    /// Type-B are deprecated.
    CableEnd: 2 bits, Other {
        /// Deprecated, USB Type-A.
        TypeA = 0,
        /// Deprecated, USB Type-B.
        TypeB = 1,
        /// Another USB Type-C plug, a detachable cable assembly.
        TypeC = 2,
        /// A captive cable assembly.
        Captive = 3,
    }
);

/// The Discover SVIDs Responder VDO (Table 6.46): two SVIDs per VDO, the list
/// ends at the first 0x0000.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SvidsVdo {
    /// SVID n, bits 31..16. 0x0000 ends the list.
    pub first: u16,
    /// SVID n+1, bits 15..0. 0x0000 ends the list.
    pub second: u16,
}

impl SvidsVdo {
    /// Reads the VDO from its 32 bits.
    pub const fn from_bits(bits: u32) -> Self {
        SvidsVdo {
            first: field(bits, 16, 16) as u16,
            second: field(bits, 0, 16) as u16,
        }
    }

    /// The 32 bits of the VDO.
    pub const fn bits(self) -> u32 {
        put(self.first as u32, 16, 16) | put(self.second as u32, 0, 16)
    }
}

impl Message {
    /// Whether the message is a Structured VDM ACK of the PD SID for `command`.
    fn pd_ack(&self, command: Command) -> bool {
        if self.message_type() != MessageType::Data(DataType::VendorDefined) {
            return false;
        }
        matches!(
            self.vdm_header(),
            Some(VdmHeader::Structured(vdm))
                if vdm.svid == PD_SID
                    && vdm.command_type == CommandType::Ack
                    && vdm.command == command
        )
    }

    /// The `DiscoveredIdentity` of a Discover Identity ACK received on `sop`:
    /// on SOP' and SOP'' the Product Type VDOs are a cable plug's or a VPD's.
    /// The header cannot tell, its bit 8 is the Port Power Role on SOP (Table
    /// 6.2).
    ///
    /// Returns `None` if the message is not a Discover Identity ACK with the PD
    /// SID, or if the ID Header, Cert Stat or Product VDO is missing.
    pub fn discovered_identity(&self, sop: Sop) -> Option<DiscoveredIdentity> {
        if !self.pd_ack(Command::DiscoverIdentity) {
            return None;
        }
        let id_header = IdHeader::from_bits(self.object(1)?);
        let xid = self.object(2)?;
        let product = ProductVdo::from_bits(self.object(3)?);
        let mut vdos: Vec<u32, 3> = Vec::new();
        for vdo in self.objects().skip(4) {
            let _ = vdos.push(vdo);
        }
        let cable_plug = matches!(sop, Sop::SopPrime | Sop::SopDoublePrime);
        Some(DiscoveredIdentity {
            id_header,
            xid,
            product,
            product_type_vdos: DiscoveredIdentity::product_type_vdos(id_header, cable_plug, &vdos),
        })
    }

    /// The SVIDs of a Discover SVIDs ACK, up to the first 0x0000.
    ///
    /// Returns `None` if the message is not a Discover SVIDs ACK with the PD
    /// SID.
    pub fn discovered_svids(&self) -> Option<Vec<u16, MAX_SVIDS>> {
        if !self.pd_ack(Command::DiscoverSvids) {
            return None;
        }
        let mut svids = Vec::new();
        for vdo in self.objects().skip(1).map(SvidsVdo::from_bits) {
            for svid in [vdo.first, vdo.second] {
                if svid == 0 {
                    return Some(svids);
                }
                let _ = svids.push(svid);
            }
        }
        Some(svids)
    }
}
