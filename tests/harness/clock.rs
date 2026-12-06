//! The virtual clock of the simulation tests: the embassy-time driver, one
//! clock per test thread, and `run`, an executor that jumps the clock to the
//! next timer whenever nothing else can run. Apart from the rest of the
//! harness so that `features/` can take it without the `raw` it needs.

use std::cell::RefCell;
use std::future::Future;
use std::pin::pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::task::{Context, Poll, Wake, Waker};

use embassy_time::{Duration, Instant};
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

/// The state of the virtual clock. It is per thread, so every test has its
/// own clock and tests run in parallel.
struct ClockState {
    /// The time in ticks of the embassy-time driver, 0 at the start of `run`.
    now: u64,
    /// The timers that wait to be woken, in the order of their expiry.
    queue: Queue,
}

thread_local! {
    static CLOCK_STATE: RefCell<ClockState> = const { RefCell::new(ClockState { now: 0, queue: Queue::new() }) };
}

/// The embassy-time driver; the time and the timers are in `CLOCK_STATE`.
struct VirtualClock;

impl Driver for VirtualClock {
    fn now(&self) -> u64 {
        CLOCK_STATE.with(|state| state.borrow().now)
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        CLOCK_STATE.with(|state| {
            state.borrow_mut().queue.schedule_wake(at, waker);
        });
    }
}

embassy_time_driver::time_driver_impl!(static CLOCK: VirtualClock = VirtualClock);

/// Wakes the timers that are due, else jumps to the next one and wakes it;
/// false when no timer is left after the due ones.
fn advance(woken: &AtomicBool) -> bool {
    CLOCK_STATE.with(|state| {
        let mut state = state.borrow_mut();
        let now = state.now;
        let next = state.queue.next_expiration(now);
        if woken.load(Ordering::Relaxed) {
            // Due now: run it before the clock moves.
            return true;
        }
        if next == u64::MAX {
            return false;
        }
        state.now = next.max(now);
        let now = state.now;
        state.queue.next_expiration(now);
        true
    })
}

/// The waker of the test future. It is set when the future asks to be polled
/// again.
struct Flag(AtomicBool);

impl Wake for Flag {
    fn wake(self: Arc<Self>) {
        self.0.store(true, Ordering::Relaxed);
    }
}

/// Runs the future to its end in virtual time, from 0, and panics when it
/// would take longer than `limit` or wait for something that never comes.
pub fn run<F: Future>(limit: Duration, future: F) -> F::Output {
    CLOCK_STATE.with(|state| {
        *state.borrow_mut() = ClockState {
            now: 0,
            queue: Queue::new(),
        }
    });
    let flag = Arc::new(Flag(AtomicBool::new(true)));
    let waker = Waker::from(flag.clone());
    let mut context = Context::from_waker(&waker);
    let mut future = pin!(future);
    let end = Instant::from_ticks(0) + limit;
    let mut polls_at_this_time = 0;
    let mut this_time = Instant::from_ticks(0);
    loop {
        if flag.0.swap(false, Ordering::Relaxed) {
            if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
                return output;
            }
            // Counted until the clock moves: timers due now wake without
            // it, so a loop on zero timeouts spins here too.
            let now = Instant::now();
            if now != this_time {
                this_time = now;
                polls_at_this_time = 0;
            }
            polls_at_this_time += 1;
            assert!(
                polls_at_this_time < 100_000,
                "spinning at {:?} without time passing",
                now
            );
            continue;
        }
        assert!(
            advance(&flag.0),
            "nothing left to wake at {:?}",
            Instant::now()
        );
        assert!(
            Instant::now() <= end,
            "still running at {:?}",
            Instant::now()
        );
    }
}
