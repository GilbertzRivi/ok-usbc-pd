//! Any payload a frame can carry, through every parser of the message layer:
//! no panic, and what is built from a parsed value parses back the same. The
//! input as a data block also goes out in chunks and comes back whole
//! (6.5.1), and as EPR capabilities keeps its object positions (6.5.18). The
//! check of the builders agrees with `is_valid`, and a message that passes
//! it goes out as a packet.

#![no_main]

use libfuzzer_sys::fuzz_target;
use ok_usbc_pd::codec::frame::{Packet, Sop};
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::blocks::{
    BatteryCapabilities, BatteryRef, CableStatus, CountryCodes, CountryInfo, ExtendedControl,
    ManufacturerInfo, ManufacturerInfoTarget, SinkCapabilitiesExtended, Status,
    VendorDefinedExtended, epr_sink_pdos, epr_source_pdos,
};
use ok_usbc_pd::message::blocks::{MAX_EPR_PDOS, MAX_SPR_PDOS, epr_capabilities};
use ok_usbc_pd::message::extended::{Chunks, ExtendedHeader, MAX_EXTENDED_BYTES};
use ok_usbc_pd::message::header::{ExtendedType, Header, Sender, SpecRevision};
use ok_usbc_pd::message::objects::{
    Alert, BatteryStatus, BistMode, CountryCode, EnterUsb, EprMode, Revision, Sido1, Sido2,
};
use ok_usbc_pd::message::pdo::{SinkPdo, SourcePdo};
use ok_usbc_pd::message::rdo::Request;
use ok_usbc_pd::message::vdm::VdmHeader;
use ok_usbc_pd::message::vdo::{
    ActiveCableVdo1, ActiveCableVdo2, DfpVdo, IdHeader, PassiveCableVdo, ProductVdo, SvidsVdo,
    UfpVdo, VpdVdo,
};

/// A value read from bits, written and read again, is the same value.
macro_rules! round_trip {
    ($bits:expr, $($kind:ty),*) => {
        $(
            let read = <$kind>::from_bits($bits);
            assert_eq!(<$kind>::from_bits(read.bits()), read);
        )*
    };
}

/// 6.5.1: a block goes out in chunks and `Chunks` puts it back. The checked
/// chunks, where the block passes, are the same and valid.
fn chunk_round_trip(data: &[u8]) {
    let block = &data[..data.len().min(MAX_EXTENDED_BYTES)];
    let kind = ExtendedType::EprSourceCapabilities;
    let chunk = |number| {
        let unchecked = Message::extended_chunk_unchecked(
            kind,
            Sender::SOURCE_DFP,
            SpecRevision::V3,
            block,
            number,
        );
        let checked =
            Message::extended_chunk(kind, Sender::SOURCE_DFP, SpecRevision::V3, block, number);
        if let Some(checked) = &checked {
            assert!(checked.is_valid());
            assert_eq!(Some(checked), unchecked.as_ref());
        }
        unchecked
    };
    let count = Message::chunk_count(block.len());
    let mut chunks = Chunks::start(&chunk(0).unwrap()).unwrap();
    for number in 1..count as u8 {
        assert_eq!(chunks.wanted(), Some(number));
        chunks.add(&chunk(number).unwrap()).unwrap();
    }
    assert!(chunks.is_complete());
    assert_eq!(chunks.data(), block);
    assert!(chunk(count as u8).is_none());
}

/// 6.5.18: SPR objects from position 1, EPR ones from position 8.
fn epr_positions(data: &[u8]) {
    let objects: Vec<u32> = data
        .chunks_exact(4)
        .map(|bytes| u32::from_le_bytes(bytes.try_into().unwrap()))
        .take(11)
        .collect();
    let split = objects
        .len()
        .min(usize::from(data.first().copied().unwrap_or(0)) % 8);
    let (spr, epr) = objects.split_at(split);
    let block = epr_capabilities(spr, epr);
    let pdos = epr_source_pdos(&block);
    for (index, &bits) in spr.iter().enumerate() {
        assert_eq!(pdos[index], (bits != 0).then(|| SourcePdo::from_bits(bits)));
    }
    for (index, &bits) in epr.iter().take(4).enumerate() {
        assert_eq!(
            pdos[MAX_SPR_PDOS + index],
            (bits != 0).then(|| SourcePdo::from_bits(bits))
        );
    }
    let _ = ok_usbc_pd::sink::epr::source_caps(&block);
}

fuzz_target!(|data: &[u8]| {
    chunk_round_trip(data);
    epr_positions(data);
    let mut messages = data
        .chunks(30)
        .filter_map(|payload| Packet::new(Sop::Sop, payload))
        .filter_map(|packet| Message::from_packet(&packet));
    let Some(first) = messages.next() else { return };

    let header = first.header();
    assert_eq!(Header::from_bits(header.bits()), header);
    let _ = header.message_type();
    assert_eq!(
        Message::from_packet(&first.to_packet_unchecked(Sop::Sop)).as_ref(),
        Some(&first)
    );
    // The checked paths agree with `is_valid`.
    assert_eq!(first.to_packet(Sop::Sop).is_some(), first.is_valid());
    assert_eq!(
        Message::from_parts(first.header(), first.body()).is_some(),
        first.is_valid()
    );
    let (bytes, len) = first.to_bytes();
    assert_eq!(Message::from_bytes(&bytes[..len]).as_ref(), Some(&first));
    let packet = first.to_packet_unchecked(Sop::SopPrime);
    let wire = Packet::from_wire(Sop::SopPrime, packet.wire_bytes()).unwrap();
    assert_eq!(wire.wire_bytes(), packet.wire_bytes());

    let objects: Vec<u32> = first.objects().collect();
    let pdos: Vec<SourcePdo> = objects
        .iter()
        .map(|&bits| SourcePdo::from_bits(bits))
        .collect();
    for pdo in &pdos {
        assert_eq!(SourcePdo::from_bits(pdo.bits()), *pdo);
    }
    for &rdo in &objects {
        if let Some(request) = Request::parse(rdo, &pdos) {
            assert_eq!(request.bits(), rdo);
            let rebuilt = Request::new(request.position(), request.power(), rdo);
            assert_eq!(Request::parse(rebuilt.bits(), &pdos), Some(rebuilt));
        }
        if let Some(request) = pdos.first().and_then(|pdo| Request::parse_for(rdo, pdo)) {
            assert_eq!(request.bits(), rdo);
        }
        let vdm = VdmHeader::from_bits(rdo);
        assert_eq!(VdmHeader::from_bits(vdm.bits()), vdm);
        round_trip!(
            rdo,
            SinkPdo,
            BatteryStatus,
            Alert,
            BistMode,
            CountryCode,
            EnterUsb,
            EprMode,
            Revision,
            Sido1,
            Sido2,
            IdHeader,
            ProductVdo,
            UfpVdo,
            DfpVdo,
            PassiveCableVdo,
            ActiveCableVdo1,
            ActiveCableVdo2,
            VpdVdo,
            SvidsVdo
        );
    }
    let _ = first.vdm_header();
    let _ = first.cable_max_current();
    for sop in [Sop::Sop, Sop::SopPrime, Sop::SopDoublePrime] {
        if let Some(cable) = first.discovered_identity(sop).and_then(|id| id.cable()) {
            let _ = cable.epr();
        }
    }
    if let Some(mode) = first.epr_mode() {
        assert_eq!(EprMode::from_bits(mode.bits()), mode);
    }
    if let Some(control) = first.extended_control() {
        assert_eq!(ExtendedControl::parse(&control.bytes()), control);
    }
    let _ = first.requested_chunk();
    let _ = first.discovered_svids();
    let _ = first.epr_request();
    let _ = first.source_info();

    if let Some(extended) = first.extended_header() {
        assert_eq!(ExtendedHeader::from_bits(extended.bits()), extended);
    }
    let _ = first.is_stray_chunk();
    let block = first.extended_data().unwrap_or(first.body());
    let _ = Status::parse(block);
    let _ = ManufacturerInfo::parse(block);
    let _ = ManufacturerInfoTarget::parse(block);
    let _ = BatteryCapabilities::parse(block);
    let _ = SinkCapabilitiesExtended::parse(block);
    let _ = CableStatus::parse(block);
    let _ = BatteryRef::parse(block);
    let _ = CountryInfo::parse(block);
    let _ = CountryCodes::parse(block);
    let _ = ExtendedControl::parse(block);
    let _ = VendorDefinedExtended::parse(block);
    let _ = VendorDefinedExtended::vendor_data(block);
    assert!(epr_source_pdos(block).len() <= MAX_EPR_PDOS);
    if let Some((spr, epr)) = ok_usbc_pd::sink::epr::source_caps(block) {
        assert!(spr.len() <= MAX_SPR_PDOS && epr.len() <= MAX_EPR_PDOS - MAX_SPR_PDOS);
    }
    assert!(epr_sink_pdos(block).len() <= MAX_EPR_PDOS);

    if let Some(mut chunks) = Chunks::start(&first) {
        for chunk in messages {
            if chunks.wanted().is_none() || chunks.add(&chunk).is_err() {
                break;
            }
        }
        assert!(chunks.data().len() <= MAX_EXTENDED_BYTES);
    }
});
