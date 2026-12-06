# Changelog

## 0.1.0 (2026-12-06)

What the crate does today, what is still experimental, and what has run on
real hardware.

### Works, tested on the host

- The message layer: every message, data object and data block of PD 3.2
  chapter 6, built only as valid data, with checks against the spec tables
  (`message`). The PHY layer: BMC, 4b5b, ordered sets, CRC-32 and a
  streaming decoder (`codec`, public with feature `codec`).
- The port: attach and detach (USB Type-C), MessageID counters, GoodCRC
  prepared in advance, retries, collision avoidance, message discarding,
  Hard Reset, Cable Reset, Error Recovery (also on a partner with our own
  Port Data Role), BIST carrier, VCONN, and with a PHY that stamps frame
  ends the delay of each GoodCRC and a log entry past tTransmit.
- The source engine with its power supervisor: Fixed, PPS and SPR AVS
  contracts, the queries of the sink, cable discovery and the Status of
  active cables, VCONN Swap, BIST Carrier and Test Data, thermal derating,
  faults and the latch.
- The sink engine: Fixed, PPS and SPR AVS contracts from a `Want`, the
  questions to the source (`SinkLink::ask`: PPS status, Status, the
  extended caps, Source_Info, Revision, Manufacturer_Info, the caps again;
  Get_Status by itself after an Alert of the source), BIST Carrier and Test
  Data, VCONN Swap and the cable plugs with feature
  `sink-cable`.
- Batteries in both engines (`set_battery` on the links, `battery`):
  Battery_Capabilities, Battery_Status, Manufacturer_Info of a battery, the
  counts in the extended caps, the Alert of a Battery Status Change.
- What the engines leave out is in the crate docs, "What the crate does not
  do": no Dual-Role, no swaps, no USB4, no Alternate Modes, no Country.
- Raw access for testing other devices (feature `raw`): a port without an
  engine, injection at any layer, GoodCRC plans, the tap, long frames.

Tests run on a virtual cable (`sim`) against the spec, source against sink
with random wants, unplugs and supply faults, and six fuzz targets (one a
hostile source against the sink). `features/check.sh` builds every feature
set and runs a contract without `raw`, as firmware builds it.

### Experimental

- The Extended Power Range up to 240 W (feature `experimental-epr`): EPR
  Mode entry and exit, EPR capabilities, EPR_Request, the keep-alive, for
  both engines. Not run on hardware yet; its API may change.

### Run on hardware

- The source on an ESP32-S3 board: contracts with a phone (PPS 7.1 V /
  3.4 A), with the crate's sink engine on an ESP32-C3 board (every Fixed
  voltage from 5 to 20 V, PPS 5 to 21 V), every query answered. Sink GoodCRC 41 to 53 us
  after the end of the frame on a sniffer.
- The codec, the message layer and the GoodCRC path counted in cycles on
  the ESP32-S3.
- Not yet: a power stage under a real load for long runs, EPR with an EPR
  cable and sink, the raw modes against a trigger board.
