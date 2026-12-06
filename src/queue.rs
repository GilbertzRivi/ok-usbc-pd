//! What the port and the engines hand to downstream: a queue of entries that
//! counts what it dropped when full (the port's logs and taps, the engines'
//! events), and the last status an engine published.

use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;

use crate::dropped::Dropped;

/// A queue of up to `N` entries from one producer to downstream. A full queue
/// drops the new entry and counts it (`Dropped`, with its rule of one task on
/// each side).
pub(crate) struct Queue<M: RawMutex, T, const N: usize> {
    /// The entries, in order.
    entries: Channel<M, T, N>,
    /// The entries `push` dropped.
    dropped: Dropped,
}

impl<M: RawMutex, T, const N: usize> Queue<M, T, N> {
    /// An empty queue.
    pub(crate) const fn new() -> Self {
        Queue {
            entries: Channel::new(),
            dropped: Dropped::new(),
        }
    }

    /// Puts `entry` on the queue; counts it as dropped if the queue is full.
    pub(crate) fn push(&self, entry: T) {
        if self.entries.try_send(entry).is_err() {
            self.dropped.count();
        }
    }

    /// Waits for the next entry and takes it.
    pub(crate) async fn next(&self) -> T {
        self.entries.receive().await
    }

    /// Takes the next entry. Returns `None` if the queue is empty.
    pub(crate) fn try_next(&self) -> Option<T> {
        self.entries.try_receive().ok()
    }

    /// The entries dropped since the last call.
    pub(crate) fn take_dropped(&self) -> u32 {
        self.dropped.take()
    }
}

/// Sets `field` to `value`. Returns whether it changed.
pub(crate) fn update<T: PartialEq>(field: &mut T, value: T) -> bool {
    let changed = *field != value;
    if changed {
        *field = value;
    }
    changed
}

/// Sets `field` to a copy of `value`, copied only when it differs. Returns
/// whether it changed.
pub(crate) fn update_from<T: PartialEq + Clone>(field: &mut T, value: &T) -> bool {
    let changed = field != value;
    if changed {
        field.clone_from(value);
    }
    changed
}

/// The last status an engine published, and a signal for each publish.
pub(crate) struct StatusCell<M: RawMutex, T> {
    /// The status as the last `publish` stored it.
    status: Mutex<M, RefCell<T>>,
    /// Signals each publish.
    changed: Signal<M, ()>,
}

impl<M: RawMutex, T: Clone> StatusCell<M, T> {
    /// A cell that holds `initial`.
    pub(crate) const fn new(initial: T) -> Self {
        StatusCell {
            status: Mutex::new(RefCell::new(initial)),
            changed: Signal::new(),
        }
    }

    /// A copy of the status.
    pub(crate) fn get(&self) -> T {
        self.status.lock(|status| status.borrow().clone())
    }

    /// Waits for the next publish.
    pub(crate) async fn changed(&self) {
        self.changed.wait().await;
    }

    /// Stores `status` and signals it. The engine calls it only for a status
    /// that changed.
    pub(crate) fn publish(&self, status: &T) {
        self.status
            .lock(|last| last.borrow_mut().clone_from(status));
        self.changed.signal(());
    }
}
