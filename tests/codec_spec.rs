//! Phase 2: the codec against PD 3.2 V1.2, chapter 5. Each test names the
//! section, table or figure it checks.

#[cfg(feature = "defmt")]
mod defmt_host;

mod support;

use ok_usbc_pd::codec::bmc::{HalfBits, LongHalfBits, max_packet_half_bits};
use ok_usbc_pd::codec::crc::{self, Crc};
use ok_usbc_pd::codec::decoder::{DecodeError, Decoder, Receive};
use ok_usbc_pd::codec::frame::{Frame, OrderedSet, Packet, Reset, Sop};
use ok_usbc_pd::codec::symbol::{Symbol, Symbols};
use rand::rngs::StdRng;
use rand::{RngExt, SeedableRng};
use support::EDGE_SLACK_UI;

/// Every `Sop` kind, for the tests that run over all of them.
const SOPS: [Sop; 5] = [
    Sop::Sop,
    Sop::SopPrime,
    Sop::SopDoublePrime,
    Sop::SopPrimeDebug,
    Sop::SopDoublePrimeDebug,
];

/// A `Receive` that takes all of `SOPS` and Cable Reset. Hard Reset is always
/// taken.
const ALL_SOPS: Receive = Receive::new(&SOPS).with_cable_reset();

/// A 5b code as Table 5.2 writes it, b4 first.
fn code(table: &str) -> u8 {
    u8::from_str_radix(table, 2).unwrap()
}

/// Bits in the order they go on the wire: each symbol from b0 to b4.
fn wire_bits(symbols: &Symbols) -> Vec<u8> {
    symbols
        .as_slice()
        .iter()
        .flat_map(|symbol| (0..5).map(move |i| (symbol.code() >> i) & 1))
        .collect()
}

/// BMC back to bits: a 1 has an edge in the middle of the bit.
fn bmc_bits(half_bits: &HalfBits) -> Vec<u8> {
    let levels: Vec<bool> = half_bits.iter().collect();
    levels
        .chunks(2)
        .map(|pair| u8::from(pair[0] != pair[1]))
        .collect()
}

/// A packet of `sop` with 0 to 7 random data objects and random bits elsewhere.
/// The Number of Data Objects of the header matches the payload.
fn random_packet(rng: &mut StdRng, sop: Sop) -> Packet {
    let objects = rng.random_range(0..=7);
    let mut payload: Vec<u8> = (0..2 + 4 * objects).map(|_| rng.random()).collect();
    payload[1] = (payload[1] & 0x8F) | ((objects as u8) << 4);
    Packet::new(sop, &payload).unwrap()
}

/// A random packet (`random_packet`) of a random one of `SOPS`.
fn random_packet_any_sop(rng: &mut StdRng) -> Packet {
    let sop = SOPS[rng.random_range(0..SOPS.len())];
    random_packet(rng, sop)
}

/// The intervals of `frame` on a line with no jitter, at the nominal bit rate
/// of 300 kbps (5.5.1, Table 5.9).
fn clean_intervals(frame: &Frame) -> Vec<u32> {
    support::intervals(&HalfBits::from(frame), support::ui_ticks(300_000.0), |_| {
        0.0
    })
}

#[test]
fn table_5_2_data_symbols() {
    let table = [
        "11110", "01001", "10100", "10101", "01010", "01011", "01110", "01111", "10010", "10011",
        "10110", "10111", "11010", "11011", "11100", "11101",
    ];
    for (nibble, entry) in table.iter().enumerate() {
        let symbol = Symbol::data(nibble as u8);
        assert_eq!(symbol.code(), code(entry), "nibble {nibble:X}");
        assert_eq!(symbol.nibble(), Some(nibble as u8));
    }
}

#[test]
fn table_5_2_k_codes() {
    assert_eq!(Symbol::SYNC_1.code(), code("11000"));
    assert_eq!(Symbol::SYNC_2.code(), code("10001"));
    assert_eq!(Symbol::SYNC_3.code(), code("00110"));
    assert_eq!(Symbol::RST_1.code(), code("00111"));
    assert_eq!(Symbol::RST_2.code(), code("11001"));
    assert_eq!(Symbol::EOP.code(), code("01101"));
}

#[test]
fn table_5_2_k_codes_and_errors_are_not_data() {
    let not_data = [
        "11000", "10001", "00110", "00111", "11001", "01101", "00000", "00001", "00010", "00011",
        "00100", "00101", "01000", "01100", "10000", "11111",
    ];
    for entry in not_data {
        assert_eq!(Symbol::from_code(code(entry)).nibble(), None, "{entry}");
    }
}

#[test]
fn table_5_3_sop_sequences() {
    use Symbol as K;
    assert_eq!(
        Sop::Sop.k_codes(),
        [K::SYNC_1, K::SYNC_1, K::SYNC_1, K::SYNC_2]
    );
    assert_eq!(
        Sop::SopPrime.k_codes(),
        [K::SYNC_1, K::SYNC_1, K::SYNC_3, K::SYNC_3]
    );
    assert_eq!(
        Sop::SopDoublePrime.k_codes(),
        [K::SYNC_1, K::SYNC_3, K::SYNC_1, K::SYNC_3]
    );
    assert_eq!(
        Sop::SopPrimeDebug.k_codes(),
        [K::SYNC_1, K::RST_2, K::RST_2, K::SYNC_3]
    );
    assert_eq!(
        Sop::SopDoublePrimeDebug.k_codes(),
        [K::SYNC_1, K::RST_2, K::SYNC_3, K::SYNC_2]
    );
}

#[test]
fn table_5_4_resets() {
    use Symbol as K;
    assert_eq!(
        Reset::Hard.k_codes(),
        [K::RST_1, K::RST_1, K::RST_1, K::RST_2]
    );
    assert_eq!(
        Reset::Cable.k_codes(),
        [K::RST_1, K::SYNC_1, K::RST_1, K::SYNC_3]
    );
}

#[test]
fn crc_5_3_1_1_4_figure_5_1_example() {
    assert_eq!(
        Crc::new().feed_all(&[0x41, 0x02], &crc::TABLE).value(),
        0x46B5_0D97
    );
    assert_eq!(
        Packet::new(Sop::Sop, &[0x41, 0x02]).unwrap().crc(),
        0x46B5_0D97
    );
}

#[test]
fn crc_5_3_1_1_4_polynomial_initial_value_complement() {
    // Byte 0x80 shifts its one bit out after 8 steps: the table entry is the
    // polynomial 0x04C1_1DB7 in the bit order the register uses.
    assert_eq!(crc::TABLE[0x80], 0x04C1_1DB7_u32.reverse_bits());
    // Initial value 0xFFFF_FFFF, remainder complemented: nothing fed gives 0.
    assert_eq!(Crc::new().value(), 0);
}

#[test]
fn crc_5_3_1_1_4_residual() {
    assert_eq!(crc::RESIDUE, 0xC704_DD7B_u32.reverse_bits());
    let mut rng = StdRng::seed_from_u64(30);
    for _ in 0..1000 {
        let packet = random_packet(&mut rng, Sop::Sop);
        assert!(
            Crc::new()
                .feed_all(packet.wire_bytes(), &crc::TABLE)
                .is_residue()
        );
        let mut broken = packet.wire_bytes().to_vec();
        let at = rng.random_range(0..broken.len());
        broken[at] ^= 1 << rng.random_range(0..8);
        assert!(!Crc::new().feed_all(&broken, &crc::TABLE).is_residue());
    }
}

/// 5.3.1.1.4: a captured packet is taken when its CRC leaves the residual.
#[test]
fn crc_5_3_1_1_4_packet_from_the_wire() {
    let wire = [0x41, 0x02, 0x97, 0x0D, 0xB5, 0x46];
    let packet = Packet::from_wire(Sop::SopPrime, &wire).unwrap();
    assert_eq!(packet.sop(), Sop::SopPrime);
    assert_eq!(packet.payload(), &[0x41, 0x02]);
    assert_eq!(packet.crc(), 0x46B5_0D97);
    assert_eq!(packet.wire_bytes(), &wire);
    for at in 0..wire.len() {
        let mut broken = wire;
        broken[at] ^= 0x10;
        assert!(Packet::from_wire(Sop::Sop, &broken).is_none());
    }
    // The CRC alone: an empty payload, as a decoder could see it.
    let empty = Packet::new(Sop::Sop, &[]).unwrap();
    assert!(Packet::from_wire(Sop::Sop, empty.wire_bytes()).is_some());
    assert!(Packet::from_wire(Sop::Sop, &wire[..3]).is_none());
    let long = Packet::new(Sop::Sop, &[0; 30]).unwrap();
    assert!(Packet::from_wire(Sop::Sop, long.wire_bytes()).is_some());
    let mut too_long = long.wire_bytes().to_vec();
    too_long.insert(0, 0);
    assert!(Packet::from_wire(Sop::Sop, &too_long).is_none());
    let mut rng = StdRng::seed_from_u64(31);
    for _ in 0..1000 {
        let packet = random_packet_any_sop(&mut rng);
        let back = Packet::from_wire(packet.sop(), packet.wire_bytes()).unwrap();
        assert_eq!(back.wire_bytes(), packet.wire_bytes());
    }
}

#[test]
fn figure_5_1_good_crc_on_the_wire() {
    // Row g) from the first bit of SOP to the last bit of EOP. The figure
    // draws the CRC most significant nibble first (4 6 B 5 0 D 9 7), against
    // its own step 3 ("reformatted into LSB first order") and against real
    // sinks (`codec_capture.rs`), so the CRC goes least significant byte
    // and nibble first: 7 9 D 0 5 B 6 4.
    let figure = "0 0 0 1 1 0 0 0 1 1 0 0 0 1 1 1 0 0 0 1 1 0 0 1 0 0 1 0 1 0 0 0 1 0 1 0 1 1 1 1 0 1 0 1 0 \
                  0 1 1 1 0 1 1 1 0 1 1 1 0 1 0 0 1 1 1 1 1 1 0 1 1 1 1 0 0 1 1 1 1 1 0 1 0 1 1 0";
    let figure: Vec<u8> = figure
        .split_whitespace()
        .map(|bit| bit.parse().unwrap())
        .collect();
    let frame = Frame::Packet(Packet::new(Sop::Sop, &[0x41, 0x02]).unwrap());
    let bits = wire_bits(&Symbols::from(&frame));
    let sop_and_payload = 20 + 4 * 5;
    let crc = 8 * 5;
    assert_eq!(bits[..sop_and_payload], figure[..sop_and_payload]);
    assert_eq!(
        bits[sop_and_payload + crc..],
        figure[sop_and_payload + crc..]
    );
    let figure_crc: Vec<&[u8]> = figure[sop_and_payload..sop_and_payload + crc]
        .chunks(5)
        .collect();
    let crc_bits: Vec<&[u8]> = bits[sop_and_payload..sop_and_payload + crc]
        .chunks(5)
        .collect();
    let reversed: Vec<&[u8]> = figure_crc.into_iter().rev().collect();
    assert_eq!(crc_bits, reversed);
}

#[test]
fn preamble_5_3_1_1_1_and_start_low_5_3_4() {
    let frame = Frame::Packet(Packet::new(Sop::Sop, &[0x41, 0x02]).unwrap());
    let half_bits = HalfBits::from(&frame);
    assert!(!half_bits.iter().next().unwrap());
    let bits = bmc_bits(&half_bits);
    let preamble: Vec<u8> = (0..64).map(|i| (i % 2) as u8).collect();
    assert_eq!(bits[..64], preamble);
    assert_eq!(bits[64..64 + 85], wire_bits(&Symbols::from(&frame)));
}

#[test]
fn bmc_5_3_3_edge_at_every_bit_and_in_the_middle_of_a_1() {
    let mut rng = StdRng::seed_from_u64(31);
    for _ in 0..200 {
        let frame = Frame::Packet(random_packet_any_sop(&mut rng));
        let levels: Vec<bool> = HalfBits::from(&frame).iter().collect();
        let bits = 64 + 5 * Symbols::from(&frame).as_slice().len();
        let mut level = true;
        for bit in 0..bits {
            assert_ne!(levels[2 * bit], level, "no edge at the start of bit {bit}");
            level = levels[2 * bit + 1];
        }
    }
}

#[test]
fn trailing_edge_and_hold_low_5_3_4() {
    let mut rng = StdRng::seed_from_u64(32);
    let mut endings = [0; 2];
    for _ in 0..200 {
        let frame = Frame::Packet(random_packet(&mut rng, Sop::Sop));
        let levels: Vec<bool> = HalfBits::from(&frame).iter().collect();
        let end = 2 * (64 + 5 * Symbols::from(&frame).as_slice().len());
        let last = levels[end - 1];
        // Items 4-6: an edge after the final bit; when it goes high, 1 UI
        // high; then low (tHoldLowBMC, 1 us min, is under 1 UI).
        let tail = &levels[end..];
        if last {
            assert_eq!(tail, [false, false]);
        } else {
            assert_eq!(tail, [true, true, false, false]);
        }
        endings[usize::from(last)] += 1;
    }
    assert!(endings[0] > 0 && endings[1] > 0);
}

#[test]
fn resets_5_3_1_2_have_no_payload_and_no_eop() {
    for reset in [Reset::Hard, Reset::Cable] {
        let symbols = Symbols::from(&Frame::Reset(reset));
        assert_eq!(symbols.as_slice(), reset.k_codes());
    }
}

#[test]
fn reception_5_3_2_every_sop_type_and_reset() {
    let mut rng = StdRng::seed_from_u64(33);
    let mut decoder = Decoder::new(support::RX_TICK_HZ, ALL_SOPS);
    for sop in SOPS {
        let frame = Frame::Packet(random_packet(&mut rng, sop));
        assert_eq!(
            support::decode_whole(&mut decoder, &clean_intervals(&frame)),
            Ok(frame)
        );
    }
    for reset in [Reset::Hard, Reset::Cable] {
        let frame = Frame::Reset(reset);
        assert_eq!(
            support::decode_whole(&mut decoder, &clean_intervals(&frame)),
            Ok(frame)
        );
    }
}

#[test]
fn reception_5_3_2_ignores_what_the_protocol_layer_did_not_ask_for() {
    let mut rng = StdRng::seed_from_u64(34);
    let mut decoder = Decoder::new(support::RX_TICK_HZ, Receive::new(&[Sop::Sop]));
    for sop in SOPS {
        let frame = Frame::Packet(random_packet(&mut rng, sop));
        let expected = if sop == Sop::Sop {
            Ok(frame.clone())
        } else {
            Err(DecodeError::Ignored(OrderedSet::Sop(sop)))
        };
        assert_eq!(
            support::decode_whole(&mut decoder, &clean_intervals(&frame)),
            expected
        );
    }
    let cable = clean_intervals(&Frame::Reset(Reset::Cable));
    assert_eq!(
        support::decode_whole(&mut decoder, &cable),
        Err(DecodeError::Ignored(OrderedSet::Reset(Reset::Cable)))
    );
    // What the protocol layer asks for can change between frames.
    decoder.set_receive(Receive::new(&[Sop::SopPrime]).with_cable_reset());
    assert_eq!(
        support::decode_whole(&mut decoder, &cable),
        Ok(Frame::Reset(Reset::Cable))
    );
    let frame = Frame::Packet(random_packet(&mut rng, Sop::Sop));
    assert_eq!(
        support::decode_whole(&mut decoder, &clean_intervals(&frame)),
        Err(DecodeError::Ignored(OrderedSet::Sop(Sop::Sop)))
    );
}

#[test]
fn reception_5_3_2_hard_reset_always() {
    let mut decoder = Decoder::new(support::RX_TICK_HZ, Receive::new(&[]));
    let frame = Frame::Reset(Reset::Hard);
    assert_eq!(
        support::decode_whole(&mut decoder, &clean_intervals(&frame)),
        Ok(frame)
    );
}

#[test]
fn payload_5_3_2_3_invalid_symbol_discards() {
    let mut rng = StdRng::seed_from_u64(35);
    let mut decoder = Decoder::new(support::RX_TICK_HZ, ALL_SOPS);
    let bad = [
        Symbol::from_code(code("00000")),
        Symbol::from_code(code("11111")),
        Symbol::SYNC_1,
        Symbol::RST_2,
    ];
    for _ in 0..500 {
        let frame = Frame::Packet(random_packet(&mut rng, Sop::Sop));
        let mut symbols = Symbols::from(&frame).as_slice().to_vec();
        let at = rng.random_range(4..symbols.len() - 1);
        symbols[at] = bad[rng.random_range(0..bad.len())];
        let half_bits = HalfBits::from(&Symbols::from_slice(&symbols).unwrap());
        let intervals = support::intervals(&half_bits, support::ui_ticks(300_000.0), |_| 0.0);
        assert_eq!(
            support::decode_whole(&mut decoder, &intervals),
            Err(DecodeError::InvalidSymbol)
        );
    }
}

#[test]
fn payload_5_3_2_3_idle_before_eop_discards() {
    let mut rng = StdRng::seed_from_u64(36);
    let mut decoder = Decoder::new(support::RX_TICK_HZ, ALL_SOPS);
    for _ in 0..500 {
        let frame = Frame::Packet(random_packet(&mut rng, Sop::Sop));
        let symbols = Symbols::from(&frame).as_slice().to_vec();
        let cut = rng.random_range(5..symbols.len());
        let half_bits = HalfBits::from(&Symbols::from_slice(&symbols[..cut]).unwrap());
        let intervals = support::intervals(&half_bits, support::ui_ticks(300_000.0), |_| 0.0);
        assert!(support::decode_whole(&mut decoder, &intervals).is_err());
    }
}

#[test]
fn payload_5_3_2_3_bad_crc_discards() {
    let mut rng = StdRng::seed_from_u64(37);
    let mut decoder = Decoder::new(support::RX_TICK_HZ, ALL_SOPS);
    for _ in 0..500 {
        let packet = random_packet(&mut rng, Sop::Sop);
        let crc = packet.crc() ^ (1 << rng.random_range(0..32));
        let frame = Frame::Packet(packet.with_crc(crc));
        assert_eq!(
            support::decode_whole(&mut decoder, &clean_intervals(&frame)),
            Err(DecodeError::Crc)
        );
    }
}

#[test]
fn table_5_9_bit_rate_and_table_5_8_receive_mask() {
    let mut rng = StdRng::seed_from_u64(38);
    let mut decoder = Decoder::new(support::RX_TICK_HZ, ALL_SOPS);
    for run in 0..20_000 {
        let bit_rate = match run % 4 {
            0 => support::MIN_BIT_RATE,
            1 => support::MAX_BIT_RATE,
            _ => rng.random_range(support::MIN_BIT_RATE..=support::MAX_BIT_RATE),
        };
        // Part of the slack as duty-cycle distortion (rising edges early,
        // falling ones late or the other way round), the rest as jitter.
        let skew = rng.random_range(-EDGE_SLACK_UI..=EDGE_SLACK_UI);
        let jitter = EDGE_SLACK_UI - skew.abs();
        let frame = if run % 10 == 0 {
            Frame::Reset(Reset::Hard)
        } else {
            Frame::Packet(random_packet_any_sop(&mut rng))
        };
        let intervals =
            support::intervals(&HalfBits::from(&frame), support::ui_ticks(bit_rate), |k| {
                let edge_skew = if k % 2 == 0 { skew } else { -skew };
                edge_skew + rng.random_range(-jitter..=jitter)
            });
        let bounds = support::split(&mut rng, &intervals);
        assert_eq!(
            support::decode(&mut decoder, &intervals, &bounds),
            Ok(frame),
            "{bit_rate} b/s, skew {skew}"
        );
    }
}

#[test]
fn tolerates_the_loss_of_the_first_edge_5_3_4() {
    let mut rng = StdRng::seed_from_u64(39);
    let mut decoder = Decoder::new(support::RX_TICK_HZ, ALL_SOPS);
    for _ in 0..500 {
        let frame = Frame::Packet(random_packet_any_sop(&mut rng));
        let intervals = clean_intervals(&frame);
        assert_eq!(
            support::decode_whole(&mut decoder, &intervals[1..]),
            Ok(frame)
        );
    }
}

/// 5.3.2.3: a transmission with a bad CRC, a bad 5b symbol or no EOP is
/// discarded. Random damage to the line: the decoder gives the frame that was
/// sent or an error, never other data.
#[test]
fn damage_never_gives_wrong_data() {
    let mut rng = StdRng::seed_from_u64(40);
    let mut decoder = Decoder::new(support::RX_TICK_HZ, ALL_SOPS);
    let mut rejected = 0;
    for _ in 0..20_000 {
        let frame = Frame::Packet(random_packet_any_sop(&mut rng));
        let mut intervals = clean_intervals(&frame);
        support::damage(&mut rng, &mut intervals);
        let bounds = support::split(&mut rng, &intervals);
        match support::decode(&mut decoder, &intervals, &bounds) {
            Ok(decoded) => assert_eq!(decoded, frame),
            Err(_) => rejected += 1,
        }
    }
    assert!(rejected > 10_000, "{rejected}");
}

#[test]
fn reset_5_3_1_2_is_the_ordered_set_alone() {
    let mut decoder = Decoder::new(support::RX_TICK_HZ, ALL_SOPS);
    for reset in [Reset::Hard, Reset::Cable] {
        let mut symbols = reset.k_codes().to_vec();
        symbols.extend([Symbol::data(0x5), Symbol::data(0xA), Symbol::data(0x3)]);
        let half_bits = HalfBits::from(&Symbols::from_slice(&symbols).unwrap());
        let intervals = support::intervals(&half_bits, support::ui_ticks(300_000.0), |_| 0.0);
        assert_eq!(
            support::decode_whole(&mut decoder, &intervals),
            Err(DecodeError::ResetWithData)
        );
    }
}

/// The crate's own behaviour, not a rule of the spec: a chunk the capture
/// overran is an error, and the decoder takes the next frame as usual.
#[test]
fn overrun_discards() {
    let mut rng = StdRng::seed_from_u64(41);
    let mut decoder = Decoder::new(support::RX_TICK_HZ, ALL_SOPS);
    let frame = Frame::Packet(random_packet(&mut rng, Sop::Sop));
    let intervals = clean_intervals(&frame);
    let chunk = support::Chunk {
        intervals: &intervals,
        ended: true,
        overrun: true,
    };
    assert_eq!(decoder.feed(&chunk), Some(Err(DecodeError::Overrun)));
    assert_eq!(support::decode_whole(&mut decoder, &intervals), Ok(frame));
}

// Raw long frames (`LongHalfBits`): the encoding of 5.3 and 5.4 past the 30
// bytes of `HalfBits`, for Unchunked Extended Messages (up to 260 bytes of
// data, 6.5.1).

/// A buffer of `words` words, all ones, that lives for the whole run:
/// `LongHalfBits::packet` takes a `'static` buffer. The tests never free it.
fn leak(words: usize) -> &'static mut [u32] {
    Box::leak(vec![0xFFFF_FFFF; words].into_boxed_slice())
}

/// The crate's own behaviour, not a rule of the spec: up to 30 bytes the long
/// half-bits are the same as `HalfBits`, words and length.
#[test]
fn long_half_bits_match_half_bits_up_to_30_bytes() {
    let mut rng = StdRng::seed_from_u64(0x10_6e);
    for _ in 0..200 {
        let packet = random_packet_any_sop(&mut rng);
        let words = LongHalfBits::words_for(packet.payload().len());
        let long = LongHalfBits::packet(packet.sop(), packet.payload(), packet.crc(), leak(words))
            .unwrap();
        let half_bits = HalfBits::from(&Frame::Packet(packet.clone()));
        assert_eq!(long.len(), half_bits.len());
        let most = max_packet_half_bits(packet.payload().len());
        assert!(most - 2 <= long.len() && long.len() <= most);
        assert_eq!(long.words(), half_bits.words());
    }
}

#[test]
fn long_packet_5_3_2_5_4_past_30_bytes() {
    let mut rng = StdRng::seed_from_u64(0x10_6f);
    let payload: Vec<u8> = (0..264).map(|_| rng.random()).collect();
    let crc = Crc::new().feed_all(&payload, &crc::TABLE).value();
    let long = LongHalfBits::packet(
        Sop::SopPrime,
        &payload,
        crc,
        leak(LongHalfBits::words_for(payload.len())),
    )
    .unwrap();

    let levels: Vec<bool> = long.iter().collect();
    let bits: Vec<u8> = levels
        .chunks(2)
        .map(|pair| u8::from(pair.len() == 2 && pair[0] != pair[1]))
        .collect();
    // 5.4: the preamble, 64 bits alternating from a 0.
    assert!(
        bits[..64]
            .iter()
            .enumerate()
            .all(|(i, &bit)| bit == (i % 2) as u8)
    );
    let symbols: Vec<u8> = bits[64..]
        .as_chunks::<5>()
        .0
        .iter()
        .map(|bits| bits.iter().rev().fold(0, |code, &bit| code << 1 | bit))
        .collect();
    let sop: Vec<u8> = Sop::SopPrime
        .k_codes()
        .iter()
        .map(|symbol| symbol.code())
        .collect();
    assert_eq!(symbols[..4], sop[..]);
    let bytes: Vec<u8> = symbols[4..4 + 2 * (payload.len() + 4)]
        .chunks(2)
        .map(|pair| {
            let low = Symbol::from_code(pair[0]).nibble().unwrap();
            let high = Symbol::from_code(pair[1]).nibble().unwrap();
            high << 4 | low
        })
        .collect();
    assert_eq!(bytes[..payload.len()], payload[..]);
    // 5.3.1.1.4: payload and CRC leave the residual.
    assert!(Crc::new().feed_all(&bytes, &crc::TABLE).is_residue());
    assert_eq!(symbols[4 + 2 * (payload.len() + 4)], Symbol::EOP.code());
}

/// The crate's own behaviour, not a rule of the spec: a buffer too short for
/// the frame comes back untouched and can be used again.
#[test]
fn long_half_bits_give_a_short_buffer_back() {
    let words = LongHalfBits::words_for(264);
    let back = LongHalfBits::packet(Sop::Sop, &[0; 264], 0, leak(words - 1)).unwrap_err();
    assert_eq!(back.len(), words - 1);
    let back = LongHalfBits::from_levels((0..65).map(|i| i % 2 == 0), leak(2)).unwrap_err();
    assert_eq!(back.len(), 2);
    let levels = LongHalfBits::from_levels((0..64).map(|i| i % 2 == 0), back).unwrap();
    assert_eq!(levels.len(), 64);
    assert_eq!(levels.words(), [0x5555_5555, 0x5555_5555]);
    assert_eq!(levels.into_buffer().len(), 2);
}

// The decoder's long buffer (`Decoder::set_long_buffer`, feature `raw`):
// packets of any length up to the buffer, an Unchunked Extended Message
// (6.5.1) or one that breaks the spec.

/// A byte buffer of `len` bytes that lives for the whole run.
fn leak_bytes(len: usize) -> &'static mut [u8] {
    Box::leak(vec![0; len].into_boxed_slice())
}

/// The intervals of a long frame on a line with no jitter at 300 kbps, as
/// `clean_intervals` gives them for a short one.
fn long_intervals(sop: Sop, payload: &[u8], crc: u32) -> Vec<u32> {
    let words = LongHalfBits::words_for(payload.len());
    let long = LongHalfBits::packet(sop, payload, crc, leak(words)).unwrap();
    let ui = support::ui_ticks(300_000.0);
    let mut edges = Vec::new();
    let mut level = true;
    for (i, high) in long.iter().enumerate() {
        if high != level {
            edges.push(i as f64);
            level = high;
        }
    }
    edges.push(long.len() as f64);
    let mut out: Vec<u32> = edges
        .windows(2)
        .map(|pair| ((pair[1] - pair[0]) / 2.0 * ui).round() as u32)
        .collect();
    out.push(0);
    out
}

/// The CRC of `payload` (5.3.1.1.4).
fn crc_of(payload: &[u8]) -> u32 {
    Crc::new().feed_all(payload, &crc::TABLE).value()
}

#[test]
fn long_buffer_takes_an_unchunked_message_6_5_1() {
    // Header, extended header with Chunked 0 and Data Size 260, the data:
    // 264 bytes, 268 with the CRC. Number of Data Objects is reserved (0).
    let mut payload = vec![0x11, 0x80, 0x04, 0x01];
    payload.extend((0..260).map(|i| i as u8));
    let intervals = long_intervals(Sop::Sop, &payload, crc_of(&payload));
    // Without a long buffer it is no PD frame.
    let mut decoder = Decoder::new(support::RX_TICK_HZ, ALL_SOPS);
    assert!(support::decode_whole(&mut decoder, &intervals).is_err());
    assert!(!decoder.has_long_buffer());
    assert!(decoder.set_long_buffer(leak_bytes(268)).is_none());
    assert!(decoder.has_long_buffer());
    assert_eq!(
        support::decode_whole(&mut decoder, &intervals),
        Ok(Frame::Long {
            sop: Sop::Sop,
            len: 268,
            crc_ok: true
        })
    );
    assert_eq!(&decoder.long_bytes()[..264], &payload[..]);
    // Taken back, the decoder is as without one.
    assert_eq!(decoder.take_long_buffer().unwrap().len(), 268);
    assert!(!decoder.has_long_buffer());
    assert!(support::decode_whole(&mut decoder, &intervals).is_err());
}

/// The crate's own behaviour, not a rule of the spec: with a long buffer
/// (feature `raw`) the decoder takes a frame of any length the buffer holds,
/// past every length of the spec; one byte short, it does not.
#[test]
fn long_buffer_has_no_limit_but_its_size() {
    // 600 bytes break every length of the spec; a buffer that holds them
    // takes them, one byte short does not.
    let payload: Vec<u8> = (0..600).map(|i| (i * 7) as u8).collect();
    let intervals = long_intervals(Sop::SopPrime, &payload, crc_of(&payload));
    let mut decoder = Decoder::new(support::RX_TICK_HZ, ALL_SOPS);
    let _ = decoder.set_long_buffer(leak_bytes(604));
    assert_eq!(
        support::decode_whole(&mut decoder, &intervals),
        Ok(Frame::Long {
            sop: Sop::SopPrime,
            len: 604,
            crc_ok: true
        })
    );
    let _ = decoder.set_long_buffer(leak_bytes(603));
    assert_eq!(
        support::decode_whole(&mut decoder, &intervals),
        Err(DecodeError::InvalidSymbol)
    );
}

#[test]
fn long_buffer_keeps_packets_and_bad_crcs_5_3_1_1_4() {
    let mut rng = StdRng::seed_from_u64(0x10_70);
    let mut decoder = Decoder::new(support::RX_TICK_HZ, ALL_SOPS);
    let _ = decoder.set_long_buffer(leak_bytes(300));
    // A valid packet still comes as a `Packet`.
    for _ in 0..50 {
        let packet = random_packet_any_sop(&mut rng);
        let frame = Frame::Packet(packet);
        assert_eq!(
            support::decode_whole(&mut decoder, &clean_intervals(&frame)),
            Ok(frame)
        );
    }
    // A bad CRC comes with its bytes, marked.
    let payload = [0x41, 0x10, 1, 2, 3, 4];
    let intervals = long_intervals(Sop::Sop, &payload, crc_of(&payload) ^ 1);
    assert_eq!(
        support::decode_whole(&mut decoder, &intervals),
        Ok(Frame::Long {
            sop: Sop::Sop,
            len: 10,
            crc_ok: false
        })
    );
    assert_eq!(&decoder.long_bytes()[..6], &payload);
}
