//! A defmt logger for the host tests, with feature `defmt` only. The lib's
//! dependencies then log and panic through defmt (embassy-sync's `Channel`
//! does), and a test binary needs the symbols a board's logger gives
//! (`_defmt_acquire`, `_defmt_release`, `_defmt_panic`, `_defmt_timestamp`).
//! Nothing is written anywhere; a defmt panic is a Rust panic.

/// The logger that drops everything defmt writes.
#[defmt::global_logger]
struct Discard;

unsafe impl defmt::Logger for Discard {
    fn acquire() {}

    unsafe fn flush() {}

    unsafe fn release() {}

    unsafe fn write(_bytes: &[u8]) {}
}

/// Turns a defmt panic into a Rust panic.
#[defmt::panic_handler]
fn panic() -> ! {
    panic!("defmt panic")
}

defmt::timestamp!("{=u64}", 0);
