# ok-usbc-pd

USB Power Delivery 3.2 for embedded Rust: a source and a sink, from the BMC
line code up to the policy engines. `no_std`, no allocation, no statics and
no hardware access - you write the PHY for your chip, the crate does the
rest.

## Features

- **Source**: Fixed, PPS and SPR AVS contracts, cable discovery, VCONN,
  thermal derating, faults and a latch, with a supervisor for the VBUS path.
- **Sink**: asks for Fixed, PPS or SPR AVS from a simple `Want`, can question
  the source, and talks to the cable plugs with `sink-cable`.
- **Port**: attach and detach, MessageID, GoodCRC prepared in advance,
  retries, collision avoidance, Hard Reset, Cable Reset, Error Recovery.
- **Message layer**: every message, data object and data block of PD 3.2
  chapter 6 as typed values, built only as valid data.
- **Codec**: BMC, 4b5b, ordered sets, CRC-32 and a streaming decoder.
- **Raw access**: a port without an engine, injection at any layer and
  GoodCRCs that are late, wrong or missing, for testing other devices.
- **Virtual cable**: two ports talk in one process, for host tests and
  fuzzing.
- **EPR**: up to 240 W, experimental.

Not in the crate: Dual-Role ports, PR_Swap, DR_Swap and FR_Swap, USB4 and
Alternate Modes. The engines answer them as the spec allows a port without
them.

## Usage

There are no default features, so pick a role:

```toml
[dependencies]
ok-usbc-pd = { version = "0.1", features = ["source"] }
```

| Feature | What it adds |
| --- | --- |
| `source` | The source port, the source engine and the power supervisor |
| `sink` | The sink port and the sink engine |
| `sink-cable` | The sink can take VCONN and talk to the cable plugs |
| `experimental-epr` | EPR for both engines, not run on hardware yet |
| `codec` | Makes the physical layer public |
| `raw` | Invalid data and the port's hooks, for testing other devices |
| `sim` | The virtual cable |
| `fake-power` | A stand-in for the source's power path, for tests |
| `defmt` | `defmt::Format` on the public value types |
| `hot-section` | Puts the receive and GoodCRC path into its own link section |

You implement the traits of `phy` for the CC lines (and of `power` for the
VBUS path of a source), build the configs and run the tasks. The crate is
async and uses `embassy-time` and `embassy-sync`; the time driver is the one
of your chip. The [documentation](https://docs.rs/ok-usbc-pd) shows how to
wire a source and a sink, what the timing needs and what each feature does.

Needs Rust 1.97 or newer.

## Status

- Tested on the host against PD 3.2 Version 1.2: source against sink on the
  virtual cable with random requests, unplugs and supply faults, and six
  fuzz targets.
- The source ran on an ESP32-S3 board with a phone (PPS) and with the crate's
  sink engine on an ESP32-C3 board: every Fixed voltage from 5 to 20 V, PPS
  from 5 to 21 V. The sink's GoodCRC came 41 to 53 us after the end of the
  frame.

## To-Do

- [ ] EPR on hardware, with an EPR cable and a real EPR sink and charger
- [ ] The raw modes on hardware, against a trigger board
- [ ] Long runs of a power stage under a real load

## License

Licensed under either of

- Apache License, Version 2.0 (`LICENSE-APACHE`)
- MIT license (`LICENSE-MIT`)

at your option.

Unless you explicitly state otherwise, any contribution intentionally
submitted for inclusion in the work by you, as defined in the Apache-2.0
license, shall be dual licensed as above, without any additional terms or
conditions.
