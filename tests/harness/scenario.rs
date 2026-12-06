//! The source against the sink with things happening, every choice from a
//! `Dice`: the random test rolls it from a seed, the fuzzer from its input.
//! Things that happen: the sink wants something else, the plug comes out
//! and goes back, the source heats up and derates or overheats, messages get
//! lost (a raw GoodCRC plan on either port), the supply fails (converter
//! writes, overvoltage, undervoltage, a sink drawing over its contract).
//! Checked:
//!
//! - Outside trouble (lost messages, a failing supply, and RECOVERY after),
//!   the sink never sends a Hard Reset, and neither end a Soft Reset: two
//!   engines of this lib never fall out of step. The source sends a Hard
//!   Reset only for its supply (a fault, a refusal, a contract the derated
//!   caps no longer cover).
//! - After a quiet spell both ends agree: the source in Ready has the
//!   contract the sink has, and VBUS is at its voltage. After trouble the
//!   sink may also have given up on PD (NoPd) and the source on the sink
//!   (NoPdSink); a replug then has to bring a contract.
//!
//! `run_epr` does the same with EPR on both ends (feature
//! `experimental-epr`) and a cable chosen by the dice: a passive EPR cable,
//! a passive 20 V one, an active EPR one with a SOP'' plug, or none. There
//! the one Soft Reset outside trouble is the sink's after a failed EPR
//! entry (9.2.26.3.2), and the ends also agree on EPR Mode; downstream
//! also allows and forbids EPR Mode at random (7.30.7.1). In both, the sink
//! asks for VCONN and gives it back at random (7.13).
//!
//! TRACE=1 prints everything both ports and engines log, as it comes.

use std::ops::Range;

use embassy_time::{Duration, Instant, Timer};
use ok_usbc_pd::port::{GoodCrcAction, GoodCrcCorruption, GoodCrcPlan};
use ok_usbc_pd::power::PowerState;
use ok_usbc_pd::sink::{SinkContractKind, SinkEvent, SinkState, Want};
use ok_usbc_pd::source::{SourceContractKind, SourceEvent, SourceHardResetReason, SourceState};
use ok_usbc_pd::units::{DeciCelsius, Milliamps, Millivolts};
use rand::RngExt;
use rand::rngs::StdRng;

use ok_usbc_pd::sim::Plug;

use super::emarker::EMarker;
use super::pair::{
    E_MARKED, PLUG, POWER_EPR, Setup, World, both_ends_setup, epr_source_config, ms, sink_epr,
    source_epr,
};

/// The quiet spell of `settle` before the ends are checked for agreement.
const QUIET: Duration = Duration::from_secs(3);
/// The time resets stay allowed after trouble ends (`Run::trouble_for`): Hard
/// Resets (tSrcRecover up to 1 s each, then new caps), Soft Resets and the
/// timeouts that lead to them.
const RECOVERY: Duration = Duration::from_secs(6);
/// The range of the time the plug stays out, in ms. It is long enough for both
/// ports to see the detach.
const UNPLUGGED: Range<u32> = 300..1500;

/// The source of every choice of a run: random numbers, or the input of the
/// fuzzer.
pub trait Dice {
    /// Picks a value in `range`, which is not empty.
    fn pick(&mut self, range: Range<u32>) -> u32;

    /// Whether there are no more choices: the run ends at the next step.
    fn exhausted(&self) -> bool {
        false
    }
}

impl Dice for StdRng {
    fn pick(&mut self, range: Range<u32>) -> u32 {
        self.random_range(range)
    }
}

/// A `Want` from the dice; with `epr`, EPR voltages are possible too.
fn random_want(dice: &mut impl Dice, epr: bool) -> Want {
    if epr {
        match dice.pick(0..4) {
            0 => {
                return Want::Fixed {
                    voltage: Millivolts([20000, 28000, 36000, 48000][dice.pick(0..4) as usize]),
                    current: Milliamps(dice.pick(100..5000)),
                };
            }
            1 => {
                return Want::Avs {
                    voltage: Millivolts(dice.pick(8000..49000)),
                    current: Milliamps(dice.pick(100..5000)),
                };
            }
            2 => {
                return Want::MostPower {
                    max_voltage: Millivolts(dice.pick(4000..49000)),
                };
            }
            _ => {}
        }
    }
    match dice.pick(0..3) {
        0 => Want::Fixed {
            voltage: Millivolts([5000, 9000, 12000, 13000, 15000, 20000][dice.pick(0..6) as usize]),
            current: Milliamps(dice.pick(100..5000)),
        },
        1 => Want::Pps {
            voltage: Millivolts(dice.pick(3000..22000)),
            current: Milliamps(dice.pick(100..5000)),
        },
        _ => Want::MostPower {
            max_voltage: Millivolts(dice.pick(4000..21000)),
        },
    }
}

/// Whether the environment variable TRACE is set.
fn traced() -> bool {
    std::env::var("TRACE").is_ok()
}

/// Prints the state of the cable and the power path and everything both ports
/// log, as it comes, when `traced()`.
fn trace(world: &World) {
    if !traced() {
        return;
    }
    let now = Instant::now().as_micros();
    eprintln!(
        "{now:>10} vbus {} cable {} plugged {}",
        world.vbus().0,
        world.cable.vbus().0,
        world.cable.is_plugged()
    );
    if let Some(telemetry) = world.power.telemetry() {
        eprintln!("{now:>10} power {telemetry:?}");
    }
    let (load, offset, overdraw, limit) = world
        .path
        .with(|path| (path.load, path.offset, path.overdraw, path.limit));
    eprintln!("{now:>10} path load {load:?} offset {offset} overdraw {overdraw} limit {limit}");
    eprintln!(
        "{now:>10} states source {:?} sink {:?}",
        world.source.status().state,
        world.sink.status().state
    );
    while let Some(entry) = world.source_port.try_next_log() {
        eprintln!("{now:>10} source port {entry:?}");
    }
    while let Some(entry) = world.sink_port.try_next_log() {
        eprintln!("{now:>10} sink port {entry:?}");
    }
}

/// The state of one run of the scenario.
struct Run<'w> {
    world: &'w World,
    /// Names the run in panics (the seed).
    tag: u64,
    /// Resets are allowed until then. It is `None` before the first trouble.
    trouble_until: Option<Instant>,
    /// Trouble since the last agreement: the ends may have given up.
    troubled: bool,
    /// What goes back in at a replug.
    plug: Plug,
    /// Sink Soft Resets owed to failed EPR entries (9.2.26.3.2).
    entry_soft_resets: std::cell::Cell<u32>,
}

impl Run<'_> {
    /// Lets `time` pass in steps of 2 ms. After trouble the supervisor's latch
    /// is cleared once it is seen, as a user would; events during trouble are
    /// taken as they come.
    async fn wait(&self, time: Duration) {
        let world = self.world;
        let end = Instant::now() + time;
        while Instant::now() < end {
            trace(world);
            let latched = world
                .power
                .telemetry()
                .is_some_and(|telemetry| telemetry.state == PowerState::Latched);
            if latched && self.troubled {
                world.power.clear_latch();
            }
            // What trouble causes is taken while it lasts.
            if self.in_trouble() {
                self.check_events();
            }
            Timer::after(ms(2)).await;
        }
    }

    /// Whether trouble is on: resets are allowed.
    fn in_trouble(&self) -> bool {
        self.trouble_until
            .is_some_and(|until| Instant::now() < until)
    }

    /// Starts trouble of `time`. Resets stay allowed for `RECOVERY` after it,
    /// and the ends may give up on each other.
    fn trouble_for(&mut self, time: Duration) {
        let until = Instant::now() + time + RECOVERY;
        self.trouble_until = Some(self.trouble_until.map_or(until, |old| old.max(until)));
        self.troubled = true;
    }

    /// Takes the events of both ends and panics on a reset that is not
    /// allowed outside trouble: a Hard Reset of the sink, or of the source for
    /// a reason other than its supply, and a Soft Reset of either end.
    fn check_events(&self) {
        let world = self.world;
        trace(world);
        let source = world.source_events();
        let sink = world.sink_events();
        if traced() {
            let now = Instant::now().as_micros();
            for event in &source {
                eprintln!("{now:>10} source {event:?}");
            }
            for event in &sink {
                eprintln!("{now:>10} sink {event:?}");
            }
        }
        if self.in_trouble() {
            return;
        }
        let tag = self.tag;
        for event in source {
            match event {
                SourceEvent::HardReset(
                    SourceHardResetReason::SupplyFault
                    | SourceHardResetReason::SupplyRefused
                    | SourceHardResetReason::ContractNotOffered,
                ) => {}
                SourceEvent::HardReset(reason) => panic!("{tag}: source Hard Reset {reason:?}"),
                SourceEvent::State(SourceState::SoftReset) => panic!("{tag}: source Soft Reset"),
                _ => {}
            }
        }
        for event in sink {
            match event {
                SinkEvent::HardReset(reason) => panic!("{tag}: sink Hard Reset {reason:?}"),
                SinkEvent::EprEntryFailed(_) => {
                    self.entry_soft_resets.set(self.entry_soft_resets.get() + 1);
                }
                SinkEvent::State(SinkState::SoftReset) if self.entry_soft_resets.get() > 0 => {
                    self.entry_soft_resets.set(self.entry_soft_resets.get() - 1);
                }
                SinkEvent::State(SinkState::SoftReset) => panic!("{tag}: sink Soft Reset"),
                _ => {}
            }
        }
    }

    /// Checks that both ends settled: the same contract, VBUS at its voltage.
    /// Returns `Err` with what is wrong if an end is not Ready or has no
    /// contract; a source cooling or waiting for new caps passes. Panics for a
    /// contract that differs or VBUS off its voltage.
    fn agreement(&self) -> Result<(), String> {
        let world = self.world;
        let tag = self.tag;
        let source = world.source.status();
        let sink = world.sink.status();
        if source.state != SourceState::Ready {
            // Only the source's own supply may keep it out of Ready.
            if matches!(
                source.state,
                SourceState::Cooling | SourceState::WaitNewCaps
            ) {
                return Ok(());
            }
            return Err(format!(
                "{tag}: source in {:?}, sink in {:?}",
                source.state, sink.state
            ));
        }
        if sink.state != SinkState::Ready {
            return Err(format!("{tag}: source Ready, sink in {:?}", sink.state));
        }
        let (Some(ours), Some(theirs)) = (source.contract, sink.contract) else {
            return Err(format!(
                "{tag}: contracts {:?} / {:?}",
                source.contract, sink.contract
            ));
        };
        assert_eq!(ours.voltage, theirs.voltage, "{tag}");
        assert_eq!(ours.position, theirs.position, "{tag}");
        assert_eq!(ours.operating, theirs.current, "{tag}");
        assert_eq!(source.epr, sink.epr, "{tag}");
        assert_eq!(ours.epr, theirs.epr, "{tag}");
        let kinds = (ours.kind, theirs.kind);
        assert!(
            matches!(
                kinds,
                (SourceContractKind::Fixed, SinkContractKind::Fixed)
                    | (SourceContractKind::Pps, SinkContractKind::Pps)
                    | (SourceContractKind::Avs, SinkContractKind::Avs)
                    | (SourceContractKind::EprAvs, SinkContractKind::Avs)
            ),
            "{tag}: {kinds:?}"
        );
        let vbus = world.vbus().0;
        let target = ours.voltage.0;
        assert!(
            vbus + 500 >= target && vbus <= target + 500,
            "{tag}: VBUS {vbus} for {target}"
        );
        Ok(())
    }

    /// Waits for an AMS under way to end (a PPS sink renews its contract every
    /// 8-10 s); one that does not end within a second stays for the check.
    async fn between_ams(&self) {
        let world = self.world;
        let deadline = Instant::now() + Duration::from_secs(1);
        while Instant::now() < deadline {
            let source = world.source.status().state;
            let sink = world.sink.status().state;
            let busy = matches!(
                source,
                SourceState::SendCaps
                    | SourceState::WaitRequest
                    | SourceState::Negotiate
                    | SourceState::TransitionSupply
                    | SourceState::Query
                    | SourceState::Alert
                    | SourceState::EprEntry
                    | SourceState::CableStatus
            ) || matches!(
                sink,
                SinkState::Startup
                    | SinkState::WaitCaps
                    | SinkState::Evaluate
                    | SinkState::SelectCapability
                    | SinkState::TransitionSink
                    | SinkState::EprEntry
                    | SinkState::EprKeepAlive
            );
            if !busy {
                return;
            }
            self.wait(ms(5)).await;
        }
    }

    /// Waits out the trouble and a quiet spell, then both ends have to agree;
    /// after trouble an end may have given up, and a replug has to bring them
    /// together.
    async fn settle(&mut self, dice: &mut impl Dice) {
        let world = self.world;
        world
            .path
            .with(|path| path.temperature = Some(DeciCelsius(300)));
        if let Some(until) = self.trouble_until {
            let left = until.saturating_duration_since(Instant::now());
            self.wait(left).await;
            self.check_events();
        }
        self.wait(QUIET).await;
        self.between_ams().await;
        self.check_events();
        match self.agreement() {
            Ok(()) => {}
            Err(why) => {
                let gave_up = world.sink.status().state == SinkState::NoPd
                    || world.source.status().state == SourceState::NoPdSink;
                assert!(self.troubled && gave_up, "{why}");
                self.replug(dice).await;
                self.wait(QUIET).await;
                self.between_ams().await;
                self.check_events();
                if let Err(why) = self.agreement() {
                    panic!("after a replug: {why}");
                }
            }
        }
        self.troubled = false;
    }

    /// Pulls the plug out for a time from `UNPLUGGED` and puts it back.
    /// Whatever breaks while the plug is out is right to break: only what
    /// comes before and after counts.
    async fn replug(&mut self, dice: &mut impl Dice) {
        let world = self.world;
        self.check_events();
        world.cable.unplug();
        self.wait(ms(u64::from(dice.pick(UNPLUGGED)))).await;
        let (source, sink) = (world.source_events(), world.sink_events());
        if traced() {
            eprintln!("unplugged: {source:?} {sink:?}");
        }
        world.cable.plug(self.plug);
    }

    /// Loses or mangles the GoodCRCs of one port for a while: the partner
    /// retries, gives up on a message, resets.
    async fn lose_messages(&mut self, dice: &mut impl Dice) {
        let world = self.world;
        let action = match dice.pick(0..5) {
            0 => GoodCrcAction::Skip,
            1 => GoodCrcAction::Delay(Duration::from_micros(u64::from(dice.pick(200..3000)))),
            2 => GoodCrcAction::Corrupt(GoodCrcCorruption::BadCrc),
            3 => GoodCrcAction::Corrupt(GoodCrcCorruption::WrongMessageId),
            _ => GoodCrcAction::Corrupt(GoodCrcCorruption::WrongRevision),
        };
        let plan = GoodCrcPlan {
            action,
            count: dice.pick(1..9),
        };
        let port = if dice.pick(0..2) == 0 {
            &world.source_port
        } else {
            &world.sink_port
        };
        let time = ms(u64::from(dice.pick(50..3000)));
        if traced() {
            eprintln!("trouble: {plan:?} for {time:?}");
        }
        self.trouble_for(time);
        port.raw().set_good_crc_plan(plan);
        self.wait(time).await;
        port.raw().set_good_crc_plan(GoodCrcPlan {
            action: GoodCrcAction::Skip,
            count: 0,
        });
    }

    /// Fails the supply for a while, then makes it fine again.
    async fn fail_supply(&mut self, dice: &mut impl Dice) {
        let world = self.world;
        let kind = dice.pick(0..4);
        let time = ms(u64::from(dice.pick(10..2000)));
        if traced() {
            eprintln!("trouble: supply {kind} for {time:?}");
        }
        self.trouble_for(time);
        world.path.with(|path| match kind {
            0 => path.fail_writes = true,
            1 => path.offset = f64::from(dice.pick(1000..6000)),
            2 => path.offset = -f64::from(dice.pick(1000..4000)),
            _ => path.overdraw = f64::from(dice.pick(15..50)) / 10.0,
        });
        self.wait(time).await;
        world.path.with(|path| {
            path.fail_writes = false;
            path.offset = 0.0;
            path.overdraw = 1.0;
        });
    }
}

/// Runs the scenario for `length` of virtual time, or until the dice run out;
/// `tag` names it in panics (the seed).
pub fn run(dice: &mut impl Dice, tag: u64, length: Duration) {
    run_with(dice, tag, length, false);
}

/// `run` with EPR on both ends and a cable from the dice.
pub fn run_epr(dice: &mut impl Dice, tag: u64, length: Duration) {
    run_with(dice, tag, length, true);
}

/// Runs the scenario; with `epr`, as `run_epr`.
fn run_with(dice: &mut impl Dice, tag: u64, length: Duration, epr: bool) {
    let world = World::new();
    let want = random_want(dice, epr);
    let mut setup = Setup::new();
    let mut plug = PLUG;
    if epr {
        setup.source = epr_source_config();
        setup.source_epr = Some(source_epr([140, 180, 240][dice.pick(0..3) as usize]));
        setup.sink_epr = Some(sink_epr());
        setup.power = POWER_EPR;
        plug = E_MARKED;
        setup.emarker = match dice.pick(0..4) {
            0 => Some(EMarker::passive(&world.cable, Milliamps(5000), true, true)),
            1 => Some(EMarker::passive(
                &world.cable,
                Milliamps(5000),
                false,
                false,
            )),
            2 => Some(EMarker::active(&world.cable, true, true, 80)),
            _ => {
                plug = PLUG;
                None
            }
        };
    }
    both_ends_setup(&world, want, length * 3, setup, async |world| {
        let mut run = Run {
            world,
            tag,
            trouble_until: None,
            troubled: false,
            plug,
            entry_soft_resets: std::cell::Cell::new(0),
        };
        world
            .path
            .with(|path| path.temperature = Some(DeciCelsius(300)));
        world.cable.plug(plug);
        let until = Instant::now() + length;
        while Instant::now() < until && !dice.exhausted() {
            match dice.pick(0..14) {
                0..=3 => world.sink.want(random_want(dice, epr)),
                4 => run.replug(dice).await,
                5 => {
                    let temperature = dice.pick(300..950) as i32;
                    world
                        .path
                        .with(|path| path.temperature = Some(DeciCelsius(temperature)));
                }
                6 => run.settle(dice).await,
                7 => run.lose_messages(dice).await,
                8 => run.fail_supply(dice).await,
                // In and out of EPR Mode as downstream asks (7.30.7.1).
                9 if epr => world.sink.allow_epr(dice.pick(0..3) != 0),
                // VCONN to the sink and back (7.13).
                10 => world.sink.request_vconn(dice.pick(0..2) == 0),
                _ => {}
            }
            run.check_events();
            run.wait(ms(u64::from(dice.pick(1..400)))).await;
        }
        run.settle(dice).await;
    });
}
