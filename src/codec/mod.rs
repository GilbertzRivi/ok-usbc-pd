//! The PHY layer's types (BMC, 4b5b, ordered sets, CRC, the decoder) with
//! constructors of valid data only; feature `raw` adds the invalid ones.
//!
//! Public with feature `codec`, private to the crate without it. The
//! transmit chain is `Frame` -> `Symbols` -> `HalfBits`; the reception side is
//! the streaming `Decoder`, fed with the PHY's intervals (PD 3.2 chapter 5).

pub mod bmc;
pub mod crc;
pub mod decoder;
pub mod frame;
pub mod symbol;
