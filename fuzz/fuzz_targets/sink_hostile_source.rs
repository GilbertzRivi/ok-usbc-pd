//! The sink engine on its port against a scripted source that sends whatever
//! the fuzzer says: any bytes as a message (any role, type, revision or
//! length the decoder lets through), caps of any objects, answers out of
//! place, Hard Resets, VBUS that comes and goes, unplugs. The oracle: no
//! panic, no spin and no wait for nothing (the harness), and every Request of
//! the sink names a position of caps the source sent in this attach.

#![no_main]

#[path = "../../tests/harness/mod.rs"]
mod harness;

use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Duration, Instant};
use harness::run;
use harness::sink::{Heard, SimSink};
use libfuzzer_sys::arbitrary::{self, Arbitrary};
use libfuzzer_sys::fuzz_target;
use ok_usbc_pd::battery::Battery;
use ok_usbc_pd::codec::frame::{Frame, Reset};
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::blocks::BatteryRef;
use ok_usbc_pd::message::header::{ControlType, DataType, MessageType, Sender, SpecRevision};
use ok_usbc_pd::message::objects::ChargingStatus;
use ok_usbc_pd::message::pdo::{FastRoleSwap, FixedSink, PpsSink, SinkPdo};
use ok_usbc_pd::message::rdo::Request;
use ok_usbc_pd::message::vdm::Identity;
use ok_usbc_pd::phy::{CcLine, NoVconn, Rp};
use ok_usbc_pd::port::{Port, PortLink};
use ok_usbc_pd::sim::{self, Cable, Plug};
use ok_usbc_pd::sink::{Sink, SinkConfig, SinkDraw, SinkLink, SinkPdp, SinkPower, SinkQuery, Want};
use ok_usbc_pd::units::{Milliamps, Millivolts};

/// Steps per run at most: each takes 300 ms of virtual time at most.
const MAX_STEPS: usize = 64;

/// A cable without an e-marker; the CC wire is CC1 at both ends.
const PLUG: Plug = Plug {
    wire: [CcLine::Cc1, CcLine::Cc1],
    e_marker: false,
};

/// What the scripted source does next, then it listens for `pause` ms.
#[derive(Arbitrary, Debug)]
enum Action {
    /// These bytes as a message, if they read as one: header and body.
    Bytes(Vec<u8>),
    /// Source_Capabilities of these objects (1 to 7), in PD 2.0 or 3.0.
    Caps { objects: Vec<u32>, pd2: bool },
    /// Fixed 5 V and 9 V at 3 A and PPS 5-11 V at 3 A: caps the sink takes.
    GoodCaps,
    /// A control message of this type (masked to 5 bits).
    Control(u8),
    /// Hard Reset Signaling.
    HardReset,
    /// VBUS at this many 100 mV.
    Vbus(u8),
    /// The cable comes out.
    Unplug,
    /// The cable goes back in.
    Replug,
    /// Rp of collision avoidance, SinkTxNG or SinkTxOK.
    SinkTxOk(bool),
    /// Downstream wants this many mV, Fixed at 1 A.
    Want(u16),
    /// Downstream asks the source `SinkQuery::ALL[n % 7]`.
    Ask(u8),
    /// Downstream declares a battery at this reference (any byte), present
    /// or not, charging by the low bits of `charging`.
    Battery {
        reference: u8,
        present: bool,
        charging: u8,
    },
}

/// One step: an action, then a pause.
#[derive(Arbitrary, Debug)]
struct Step {
    action: Action,
    pause: u8,
}

/// The sink's config: 5 V and 9 V Fixed, PPS 5-11 V, 3 A each.
fn config() -> SinkConfig {
    let fixed = |voltage| {
        SinkPdo::Fixed(FixedSink {
            voltage: Millivolts(voltage),
            max_current: Milliamps(3000),
            dual_role_power: false,
            higher_capability: voltage == 5000,
            unconstrained_power: false,
            usb_communications_capable: false,
            dual_role_data: false,
            fast_role_swap: FastRoleSwap::NotSupported,
        })
    };
    SinkConfig {
        pdos: heapless::Vec::from_slice(&[
            fixed(5000),
            fixed(9000),
            SinkPdo::Pps(PpsSink {
                min_voltage: Millivolts(5000),
                max_voltage: Millivolts(11000),
                max_current: Milliamps(3000),
            }),
        ])
        .unwrap(),
        want: Want::Fixed {
            voltage: Millivolts(9000),
            current: Milliamps(2000),
        },
        usb_communications_capable: false,
        no_usb_suspend: true,
        identity: Identity {
            vid: 0xFFFF,
            pid: 0,
            xid: 0,
            bcd_device: 0x0100,
        },
        fw_version: 1,
        hw_version: 1,
        manufacturer: heapless::Vec::new(),
        pdp: SinkPdp {
            minimum: 5,
            operational: 18,
            maximum: 33,
        },
    }
}

/// A load that takes what the engine allows.
struct Load;

impl SinkPower for Load {
    async fn set(&mut self, _draw: SinkDraw) {}
}

/// The caps the sink takes: 5 V, 9 V at 3 A, PPS 5-11 V at 3 A.
fn good_caps() -> [u32; 3] {
    let fixed = |volts_50mv: u32, unconstrained: u32| unconstrained << 27 | volts_50mv << 10 | 300;
    let pps = 0b11 << 30 | 110 << 17 | 50 << 8 | 60;
    [fixed(100, 1), fixed(180, 0), pps]
}

/// What the oracle keeps of one attach: the most PDOs of caps the source sent.
struct Attach {
    most_pdos: usize,
}

impl Attach {
    /// Checks a message the sink sent: a Request names a PDO of the caps.
    fn heard(&self, message: &Message) {
        if message.message_type() == MessageType::Data(DataType::Request) {
            let position = usize::from(Request::position_of(message.object(0).unwrap_or(0)));
            assert!(
                (1..=self.most_pdos).contains(&position),
                "Request for position {position} of {} PDOs",
                self.most_pdos
            );
        }
    }
}

fuzz_target!(|steps: Vec<Step>| {
    let cable = Cable::new();
    let port_link = PortLink::<NoopRawMutex>::new();
    let sink_link = SinkLink::<NoopRawMutex>::new();
    let (phy_a, cc_a, phy_b, cc_b) = cable.ends();
    let (mut port, handle) = Port::new_sink(
        &port_link,
        phy_a,
        cc_a,
        cc_a,
        NoVconn,
        sim::SINK_PORT_CONFIG,
    )
    .unwrap();
    let mut sink = Sink::new(&sink_link, handle, Load, config()).unwrap();
    let mut source = SimSink::source(phy_b, cc_b, CcLine::Cc1, Rp::SinkTxOk);

    let body = async {
        cable.set_vbus(Millivolts(5000));
        cable.plug(PLUG);
        let mut attach = Attach { most_pdos: 0 };
        for step in steps.iter().take(MAX_STEPS) {
            let message = match &step.action {
                Action::Bytes(bytes) => Message::from_bytes(bytes),
                Action::Caps { objects, pd2 } => {
                    let count = objects.len().clamp(1, 7);
                    let mut objects = objects.clone();
                    objects.resize(count, 0);
                    let revision = if *pd2 {
                        SpecRevision::V2
                    } else {
                        SpecRevision::V3
                    };
                    Some(Message::data_unchecked(
                        DataType::SourceCapabilities,
                        Sender::SOURCE_DFP,
                        revision,
                        &objects,
                    ))
                }
                Action::GoodCaps => Some(Message::data_unchecked(
                    DataType::SourceCapabilities,
                    Sender::SOURCE_DFP,
                    SpecRevision::V3,
                    &good_caps(),
                )),
                Action::Control(kind) => Some(Message::control_unchecked(
                    ControlType::from_code(kind & 0x1F),
                    Sender::SOURCE_DFP,
                    SpecRevision::V3,
                )),
                Action::HardReset => {
                    source.transmit(Frame::Reset(Reset::Hard));
                    source.reset_message_id();
                    attach.most_pdos = 0;
                    None
                }
                Action::Vbus(tenths) => {
                    cable.set_vbus(Millivolts(u32::from(*tenths) * 100));
                    None
                }
                Action::Unplug => {
                    cable.unplug();
                    attach.most_pdos = 0;
                    None
                }
                Action::Replug => {
                    source.reset_message_id();
                    cable.plug(PLUG);
                    None
                }
                Action::SinkTxOk(ok) => {
                    source.set_rp(if *ok { Rp::SinkTxOk } else { Rp::SinkTxNg });
                    None
                }
                Action::Want(millivolts) => {
                    sink_link.want(Want::Fixed {
                        voltage: Millivolts(u32::from(*millivolts)),
                        current: Milliamps(1000),
                    });
                    None
                }
                Action::Battery {
                    reference,
                    present,
                    charging,
                } => {
                    let charging = match charging % 3 {
                        0 => ChargingStatus::Charging,
                        1 => ChargingStatus::Discharging,
                        _ => ChargingStatus::Idle,
                    };
                    let battery = present.then_some(Battery {
                        vid: 0xFFFF,
                        pid: 0,
                        design_capacity: Some(500),
                        last_full_charge_capacity: None,
                        present_capacity: Some(u16::from(*reference) * 10),
                        charging,
                    });
                    sink_link.set_battery(BatteryRef(*reference), battery);
                    None
                }
                Action::Ask(which) => {
                    let all = SinkQuery::ALL;
                    sink_link.ask(all[usize::from(*which) % all.len()]);
                    None
                }
            };
            if let Some(message) = message {
                if message.message_type() == MessageType::Data(DataType::SourceCapabilities) {
                    attach.most_pdos = attach.most_pdos.max(message.object_count());
                }
                if source.send(message).await.is_none() {
                    // No GoodCRC: the MessageIDs are anyone's guess now.
                    source.reset_message_id();
                }
            }
            let until = Instant::now() + Duration::from_millis(u64::from(step.pause) + 1);
            while let Some(left) = until.checked_duration_since(Instant::now()) {
                match source.hear(left).await {
                    Some(Heard::Message { message, .. }) => attach.heard(&message),
                    Some(Heard::HardReset) => attach.most_pdos = 0,
                    Some(_) => {}
                    None => break,
                }
            }
            while sink_link.try_next_event().is_some() {}
        }
    };
    run(Duration::from_secs(60), async {
        match select(
            async { embassy_futures::join::join(port.run(), sink.run()).await.0 },
            body,
        )
        .await
        {
            Either::Second(()) => {}
            Either::First(never) => never,
        }
    });
});
