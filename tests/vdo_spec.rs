//! The VDOs of the PD SID's Structured VDMs against PD 3.2 V1.2, 6.4.12.
//! Each test names the section, table or figure it checks.

#![allow(
    clippy::identity_op,
    clippy::unusual_byte_groupings,
    reason = "fields as the spec tables write them"
)]

#[cfg(feature = "defmt")]
mod defmt_host;

use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::header::{DataType, Sender, SpecRevision};
use ok_usbc_pd::message::vdm::{Command, CommandType, Identity, PD_SID, SvdmVersion, VdmHeader};
use ok_usbc_pd::message::vdo::{
    ActiveCableVdo1, ActiveCableVdo2, CableEnd, CablePlugProductType, ConnectorType,
    DfpProductType, DfpVdo, DiscoveredIdentity, IdHeader, PassiveCableVdo, ProductTypeVdos,
    ProductVdo, SvidsVdo, UfpProductType, UfpVdo, UsbSpeed, VpdVdo,
};
use ok_usbc_pd::port::Sop;
use ok_usbc_pd::units::Milliamps;

/// A Vendor_Defined message from `sender` with the VDM Header of an ACK of
/// `command` (PD SID, SVDM 2.1), followed by `vdos`.
fn ack(command: Command, sender: Sender, vdos: &[u32]) -> Message {
    let vdm = VdmHeader::structured(PD_SID, SvdmVersion::V2_1, CommandType::Ack, command);
    let mut objects = vec![vdm.bits()];
    objects.extend_from_slice(vdos);
    Message::data(DataType::VendorDefined, sender, SpecRevision::V3, &objects).unwrap()
}

#[test]
fn table_6_34_id_header_vdo() {
    let header = IdHeader {
        usb_host: true,
        usb_device: false,
        product_type: 0b010,
        modal_operation: true,
        dfp_product_type: DfpProductType::Host,
        connector: ConnectorType::Receptacle,
        vid: 0x1209,
    };
    let bits = 1 << 31 | 0b010 << 27 | 1 << 26 | 0b010 << 23 | 0b10 << 21 | 0x1209;
    assert_eq!(header.bits(), bits);
    assert_eq!(IdHeader::from_bits(bits), header);
    assert_eq!(header.ufp_product_type(), UfpProductType::Peripheral);
    // Bits 20..16 are reserved.
    assert_eq!(IdHeader::from_bits(bits | 0x1F << 16), header);
    // From SOP' the same bits name a cable plug's type.
    let cable = IdHeader::from_bits(0b100 << 27 | 0b11 << 21);
    assert_eq!(
        cable.cable_plug_product_type(),
        CablePlugProductType::ActiveCable
    );
    assert_eq!(cable.connector, ConnectorType::Plug);
}

#[test]
fn tables_6_35_6_36_6_37_product_types() {
    for (code, ufp) in [
        (0, UfpProductType::NotUfp),
        (1, UfpProductType::Hub),
        (2, UfpProductType::Peripheral),
        (3, UfpProductType::Psd),
        (5, UfpProductType::Ama),
        (4, UfpProductType::Other(4)),
    ] {
        assert_eq!(UfpProductType::from_code(code), ufp);
    }
    for (code, cable) in [
        (0, CablePlugProductType::NotCablePlug),
        (3, CablePlugProductType::PassiveCable),
        (4, CablePlugProductType::ActiveCable),
        (6, CablePlugProductType::Vpd),
        (5, CablePlugProductType::Other(5)),
    ] {
        assert_eq!(CablePlugProductType::from_code(code), cable);
    }
    for (code, dfp) in [
        (0, DfpProductType::NotDfp),
        (1, DfpProductType::Hub),
        (2, DfpProductType::Host),
        (3, DfpProductType::PowerBrick),
        (4, DfpProductType::Amc),
        (5, DfpProductType::Other(5)),
    ] {
        assert_eq!(DfpProductType::from_code(code), dfp);
    }
    // Product Type is 3 bits (Table 6.34): a code is its low 3 bits.
    assert_eq!(
        UfpProductType::from_code(0b1000 | 2),
        UfpProductType::Peripheral
    );
    assert_eq!(DfpProductType::Other(0b1000 | 5).code(), 5);
}

#[test]
fn tables_6_34_6_42_two_and_three_bit_codes() {
    // Connector Type (Table 6.34) and the far end of a cable (Table 6.42)
    // are 2 bits, USB Highest Speed 3 bits (Tables 6.40, 6.42, 6.43).
    assert_eq!(ConnectorType::from_code(0b100 | 0b11), ConnectorType::Plug);
    assert_eq!(CableEnd::from_code(0b100 | 0b10), CableEnd::TypeC);
    assert_eq!(UsbSpeed::from_code(0b1000 | 0b101), UsbSpeed::Other(0b101));
    assert_eq!(UsbSpeed::Other(0b1000 | 0b101).code(), 0b101);
}

#[test]
fn table_6_39_product_vdo() {
    let product = ProductVdo {
        pid: 0xABCD,
        bcd_device: 0x0102,
    };
    assert_eq!(product.bits(), 0xABCD_0102);
    assert_eq!(ProductVdo::from_bits(0xABCD_0102), product);
}

#[test]
fn table_6_40_ufp_vdo() {
    let ufp = UfpVdo {
        version: 0b011,
        usb4: true,
        usb3_2: true,
        usb2: 0b10,
        vconn_power: 0b011,
        vconn_required: true,
        vbus_required: false,
        alt_modes_without_reconfig: true,
        alt_modes_with_reconfig: false,
        tbt3_alt_mode: true,
        highest_speed: UsbSpeed::Gen3,
    };
    let bits = 0b011 << 29
        | 1 << 27
        | 1 << 26
        | 0b10 << 24
        | 0b011 << 8
        | 1 << 7
        | 1 << 6
        | 1 << 5
        | 1 << 3
        | 0b011;
    assert_eq!(ufp.bits(), bits);
    assert_eq!(UfpVdo::from_bits(bits), ufp);
    // USB 2.0 Device Capability 0b11 is Invalid: read as 0b00.
    assert_eq!(UfpVdo::from_bits(0b11 << 24).usb2, 0b00);
    // Bit 6 set means VBUS not required.
    assert!(UfpVdo::from_bits(0).vbus_required);
}

#[test]
fn table_6_41_dfp_vdo() {
    let dfp = DfpVdo {
        version: 0b010,
        usb4_host: false,
        usb3_2_host: true,
        usb2_host: true,
        port_number: 7,
    };
    let bits = 0b010 << 29 | 1 << 25 | 1 << 24 | 7;
    assert_eq!(dfp.bits(), bits);
    assert_eq!(DfpVdo::from_bits(bits), dfp);
}

#[test]
fn table_6_42_passive_cable_vdo() {
    let cable = PassiveCableVdo {
        hw_version: 0x3,
        fw_version: 0x5,
        vdo_version: 0,
        far_end: CableEnd::TypeC,
        epr_capable: true,
        latency: 0b0010,
        vconn_required: false,
        max_vbus_50v: true,
        vbus_current: Milliamps(5000),
        highest_speed: UsbSpeed::Gen2,
    };
    let bits =
        0x3 << 28 | 0x5 << 24 | 0b10 << 18 | 1 << 17 | 0b0010 << 13 | 0b11 << 9 | 0b10 << 5 | 0b010;
    assert_eq!(cable.bits(), bits);
    assert_eq!(PassiveCableVdo::from_bits(bits), cable);
    // The deprecated voltages read as 20 V, the invalid currents as 3 A.
    let odd = PassiveCableVdo::from_bits(0b01 << 9 | 0b11 << 5);
    assert!(!odd.max_vbus_50v);
    assert_eq!(odd.vbus_current, Milliamps(3000));
    assert_eq!(PassiveCableVdo::from_bits(0).vbus_current, Milliamps(3000));
}

#[test]
fn table_6_43_active_cable_vdo1() {
    let cable = ActiveCableVdo1 {
        hw_version: 1,
        fw_version: 2,
        vdo_version: 0b011,
        far_end: CableEnd::Captive,
        epr_capable: false,
        latency: 0b1001,
        both_ends_active: true,
        max_vbus_50v: false,
        sbu_supported: false,
        sbu_active: false,
        vbus_current: Milliamps(3000),
        vbus_through_cable: true,
        sop_double_prime: true,
        highest_speed: UsbSpeed::Gen4,
    };
    let bits = 1 << 28
        | 2 << 24
        | 0b011 << 21
        | 0b11 << 18
        | 0b1001 << 13
        | 0b11 << 11
        | 1 << 8
        | 0b01 << 5
        | 1 << 4
        | 1 << 3
        | 0b100;
    assert_eq!(cable.bits(), bits);
    assert_eq!(ActiveCableVdo1::from_bits(bits), cable);
    // Bit 8 clear: SBU connections supported.
    assert!(ActiveCableVdo1::from_bits(0).sbu_supported);
}

#[test]
fn table_6_44_active_cable_vdo2() {
    let cable = ActiveCableVdo2 {
        max_operating_temperature: 70,
        shutdown_temperature: 85,
        u3_power: 0b010,
        u3_through_u3s: true,
        optical: false,
        retimer: true,
        usb4: true,
        usb2_hub_hops: 1,
        usb2: false,
        usb3_2: true,
        two_lanes: true,
        optically_isolated: false,
        usb4_asymmetric: true,
        gen2_or_higher: true,
    };
    let bits = 70 << 24
        | 85 << 16
        | 0b010 << 12
        | 1 << 11
        | 1 << 9
        | 1 << 6
        | 1 << 5
        | 1 << 3
        | 1 << 1
        | 1;
    assert_eq!(cable.bits(), bits);
    assert_eq!(ActiveCableVdo2::from_bits(bits), cable);
    // U3/CLd Power 0b111 is Invalid: read as 0b000.
    assert_eq!(ActiveCableVdo2::from_bits(0b111 << 12).u3_power, 0b000);
}

#[test]
fn table_6_45_vpd_vdo() {
    let vpd = VpdVdo {
        hw_version: 4,
        fw_version: 6,
        vdo_version: 0,
        charge_through_5a: true,
        vbus_impedance: 20,
        ground_impedance: 15,
        charge_through: true,
    };
    // VBUS impedance in 2 mOhm steps at 12..7, ground in 1 mOhm at 6..1.
    let bits = 4 << 28 | 6 << 24 | 1 << 14 | 10 << 7 | 15 << 1 | 1;
    assert_eq!(vpd.bits(), bits);
    assert_eq!(VpdVdo::from_bits(bits), vpd);
}

#[test]
fn figure_6_5_discover_identity_ufp_dfp_drd() {
    let id_header = |ufp: u32, dfp: u32| ufp << 27 | dfp << 23 | 0b10 << 21 | 0x1209;
    let ufp_vdo = 0b011 << 29 | 0b10 << 24;
    let dfp_vdo = 0b010 << 29 | 1;
    let port = Sender::SOURCE_DFP;
    let product = 0xABCD_0100;

    let ufp = ack(
        Command::DiscoverIdentity,
        port,
        &[id_header(0b010, 0), 7, product, ufp_vdo],
    );
    let identity = ufp.discovered_identity(Sop::Sop).unwrap();
    assert_eq!(identity.xid, 7);
    assert_eq!(identity.product.pid, 0xABCD);
    assert_eq!(
        identity.product_type_vdos,
        ProductTypeVdos::Ufp(UfpVdo::from_bits(ufp_vdo))
    );

    let dfp = ack(
        Command::DiscoverIdentity,
        port,
        &[id_header(0, 0b011), 0, product, dfp_vdo],
    );
    assert_eq!(
        dfp.discovered_identity(Sop::Sop).unwrap().product_type_vdos,
        ProductTypeVdos::Dfp(DfpVdo::from_bits(dfp_vdo))
    );

    // A DRD: UFP VDO, the pad, DFP VDO; 7 objects in all.
    let drd = ack(
        Command::DiscoverIdentity,
        port,
        &[id_header(0b001, 0b010), 0, product, ufp_vdo, 0, dfp_vdo],
    );
    assert_eq!(drd.header().objects(), 7);
    assert_eq!(
        drd.discovered_identity(Sop::Sop).unwrap().product_type_vdos,
        ProductTypeVdos::Drd(UfpVdo::from_bits(ufp_vdo), DfpVdo::from_bits(dfp_vdo))
    );

    // A PSD brings no Product Type VDO.
    let psd = ack(
        Command::DiscoverIdentity,
        port,
        &[id_header(0b011, 0), 0, product],
    );
    assert_eq!(
        psd.discovered_identity(Sop::Sop).unwrap().product_type_vdos,
        ProductTypeVdos::None
    );

    // More VDOs than the ID Header announces are kept as they are.
    let odd = ack(
        Command::DiscoverIdentity,
        port,
        &[id_header(0b011, 0), 0, product, 42],
    );
    let ProductTypeVdos::Unknown(vdos) =
        odd.discovered_identity(Sop::Sop).unwrap().product_type_vdos
    else {
        panic!()
    };
    assert_eq!(vdos.as_slice(), &[42]);
}

#[test]
fn figure_6_5_discover_identity_cable_and_vpd() {
    let plug = Sender::CablePlug;
    let passive = 0b10 << 18 | 0b0001 << 13 | 0b10 << 5;
    let ack_passive = ack(
        Command::DiscoverIdentity,
        plug,
        &[0b011 << 27 | 0b11 << 21, 0, 0, passive],
    );
    let identity: DiscoveredIdentity = ack_passive.discovered_identity(Sop::SopPrime).unwrap();
    assert_eq!(
        identity.product_type_vdos,
        ProductTypeVdos::PassiveCable(PassiveCableVdo::from_bits(passive))
    );
    // The lib's own reading of the cable current agrees.
    assert_eq!(ack_passive.cable_max_current(), Some(Milliamps(5000)));

    let vdo1 = 0b011 << 21 | 0b10 << 11 | 0b01 << 5 | 1 << 4;
    let vdo2 = 60 << 24 | 80 << 16;
    let active = ack(
        Command::DiscoverIdentity,
        plug,
        &[0b100 << 27 | 0b11 << 21, 0, 0, vdo1, vdo2],
    );
    assert_eq!(
        active
            .discovered_identity(Sop::SopPrime)
            .unwrap()
            .product_type_vdos,
        ProductTypeVdos::ActiveCable(
            ActiveCableVdo1::from_bits(vdo1),
            ActiveCableVdo2::from_bits(vdo2)
        )
    );

    let vpd = 1 << 14 | 10 << 7 | 12 << 1 | 1;
    let ack_vpd = ack(
        Command::DiscoverIdentity,
        plug,
        &[0b110 << 27 | 0b11 << 21, 0, 0, vpd],
    );
    assert_eq!(
        ack_vpd
            .discovered_identity(Sop::SopPrime)
            .unwrap()
            .product_type_vdos,
        ProductTypeVdos::Vpd(VpdVdo::from_bits(vpd))
    );

    // The same product type bits from SOP read as a UFP's: 0b011 is a PSD.
    let from_port = ack(
        Command::DiscoverIdentity,
        Sender::SOURCE_DFP,
        &[0b011 << 27, 0, 0, passive],
    );
    assert!(matches!(
        from_port
            .discovered_identity(Sop::Sop)
            .unwrap()
            .product_type_vdos,
        ProductTypeVdos::Unknown(_)
    ));
}

/// Figure 6.5, Tables 6.35 and 6.37: the lib's own Discover Identity ACKs
/// read back: a source as a Power Brick with its DFP VDO and the XID, a PSD
/// sink with no Product Type VDO. A request is no identity.
#[test]
fn discover_identity_of_the_libs_own_acks() {
    let identity = Identity {
        vid: 0x1209,
        pid: 0xABCD,
        xid: 0x0102_0304,
        bcd_device: 0x0100,
    };
    let source = Message::discover_identity_ack(
        &identity,
        SvdmVersion::V2_1,
        Sender::SOURCE_DFP,
        SpecRevision::V3,
    )
    .unwrap();
    let found = source.discovered_identity(Sop::Sop).unwrap();
    assert_eq!(found.id_header.dfp_product_type, DfpProductType::PowerBrick);
    assert_eq!(found.xid, identity.xid);
    assert!(matches!(found.product_type_vdos, ProductTypeVdos::Dfp(_)));
    let sink = Message::discover_identity_ack_psd(
        &identity,
        SvdmVersion::V2_1,
        Sender::SINK_UFP,
        SpecRevision::V3,
    )
    .unwrap();
    let found = sink.discovered_identity(Sop::Sop).unwrap();
    assert_eq!(found.id_header.ufp_product_type(), UfpProductType::Psd);
    assert_eq!(found.product_type_vdos, ProductTypeVdos::None);
    // A request or a NAK is no identity.
    assert!(
        Message::discover_identity(Sender::SOURCE_DFP, SpecRevision::V3)
            .unwrap()
            .discovered_identity(Sop::Sop)
            .is_none()
    );
}

#[test]
fn table_6_46_figure_6_6_discover_svids() {
    let svids = SvidsVdo {
        first: 0xFF01,
        second: 0x8087,
    };
    assert_eq!(svids.bits(), 0xFF01_8087);
    assert_eq!(SvidsVdo::from_bits(0xFF01_8087), svids);
    let port = Sender::SINK_UFP;
    // Two SVIDs: a closing VDO of 0x0000.
    let two = ack(Command::DiscoverSvids, port, &[0xFF01_8087, 0]);
    assert_eq!(
        two.discovered_svids().unwrap().as_slice(),
        &[0xFF01, 0x8087]
    );
    // Three: the last half is 0x0000.
    let three = ack(Command::DiscoverSvids, port, &[0xFF01_8087, 0x1234_0000]);
    assert_eq!(
        three.discovered_svids().unwrap().as_slice(),
        &[0xFF01, 0x8087, 0x1234]
    );
    // None at all.
    let none = ack(Command::DiscoverSvids, port, &[0]);
    assert!(none.discovered_svids().unwrap().is_empty());
    // Twelve over six VDOs, no room for a closing one.
    let twelve: Vec<u32> = (0..6).map(|i| 0x1000_1001 + i * 0x0002_0002).collect();
    let all = ack(Command::DiscoverSvids, port, &twelve);
    assert_eq!(all.discovered_svids().unwrap().len(), 12);
    assert!(two.discovered_identity(Sop::Sop).is_none());
}

/// Table 6.43, Figure 6.5: an active cable plug sends Active Cable VDO1 and
/// VDO2. One that sends VDO1 alone fits no product type: its VDOs are
/// `Unknown`, it is no cable to `cable`, and `cable_max_current` has no
/// rating for it.
#[test]
fn table_6_43_active_cable_without_vdo2_is_unknown() {
    let vdo1 = 0b011 << 21 | 0b10 << 11 | 0b10 << 5 | 1 << 4;
    let active = ack(
        Command::DiscoverIdentity,
        Sender::CablePlug,
        &[0b100 << 27 | 0b11 << 21, 0, 0, vdo1],
    );
    let identity = active.discovered_identity(Sop::SopPrime).unwrap();
    assert!(matches!(
        identity.product_type_vdos,
        ProductTypeVdos::Unknown(_)
    ));
    assert_eq!(identity.cable(), None);
    assert_eq!(active.cable_max_current(), None);
}
