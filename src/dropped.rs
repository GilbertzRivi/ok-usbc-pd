//! `Dropped`: the count of entries a full queue dropped (the port's logs,
//! the engines' events), so the consumer can say how many it missed.

use core::sync::atomic::{AtomicU32, Ordering};

/// Entries a full queue dropped, counted by the producer and taken by the
/// consumer.
///
/// Correct only with one caller of `count` and one caller of `take`, each
/// always the same task. Each side writes only its own counter, with a load
/// and a store and no atomic read-modify-write (not every target has it).
/// That is why no entry is lost between counting and taking, but two tasks
/// counting at once can lose a count, and two tasks taking at once can
/// both return the same entries.
pub(crate) struct Dropped {
    /// The entries dropped so far, wrapping; the producer's counter.
    counted: AtomicU32,
    /// `counted` as the last take read it; the consumer's counter.
    taken: AtomicU32,
}

impl Dropped {
    /// Makes a count at 0.
    pub(crate) const fn new() -> Self {
        Dropped {
            counted: AtomicU32::new(0),
            taken: AtomicU32::new(0),
        }
    }

    /// One more dropped entry; only the producer calls it.
    pub(crate) fn count(&self) {
        let counted = self.counted.load(Ordering::Relaxed);
        self.counted
            .store(counted.wrapping_add(1), Ordering::Relaxed);
    }

    /// The entries dropped since the last take; only the consumer calls it.
    pub(crate) fn take(&self) -> u32 {
        let counted = self.counted.load(Ordering::Relaxed);
        let new = counted.wrapping_sub(self.taken.load(Ordering::Relaxed));
        self.taken.store(counted, Ordering::Relaxed);
        new
    }
}
