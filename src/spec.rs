//! Values of PD 3.2 that more than one module uses: voltages, currents and
//! power of the PDOs, the units of the message fields, timers and counters,
//! and a few values the engines share. Each is written here once.

use embassy_time::Duration;

use crate::message::blocks::{MAX_EPR_PDOS, MAX_SPR_PDOS};
use crate::units::{Milliamps, Millivolts};

/// vSafe5V, the voltage of the first Fixed PDO and of VBUS before a contract
/// (Table 4.8, 6.4.1.1).
pub(crate) const VSAFE_5V: Millivolts = Millivolts(5000);
/// The highest VBUS that is vSafe0V, which is 0 to 0.8 V (Table 4.8).
pub(crate) const VSAFE_0V_MAX: Millivolts = Millivolts(800);
/// The highest Fixed voltage of SPR, also the top of the SPR AVS APDO
/// (Table 3.1, Table 6.15).
pub(crate) const SPR_MAX_VOLTAGE: Millivolts = Millivolts(20000);
/// The highest Maximum Voltage of an SPR PPS APDO (Table 4.2, Table 6.14).
pub(crate) const PPS_MAX_VOLTAGE: Millivolts = Millivolts(21000);
/// The lowest voltage of the SPR AVS APDO (Table 6.15).
pub(crate) const SPR_AVS_MIN: Millivolts = Millivolts(9000);
/// The end of the first current tier of the SPR AVS APDO and its lowest top:
/// 15 V, a Fixed PDO the APDO needs (Table 6.15, Table 3.1 note 1).
pub(crate) const SPR_AVS_TIER: Millivolts = Millivolts(15000);
/// The lowest voltage of the EPR AVS APDO (Table 3.5, Table 6.16).
pub(crate) const EPR_AVS_MIN: Millivolts = Millivolts(15000);
/// The EPR Fixed voltages, lowest first (Table 3.5).
pub(crate) const EPR_FIXED_VOLTAGES: [Millivolts; 3] =
    [Millivolts(28000), Millivolts(36000), Millivolts(48000)];
/// The highest EPR voltage (Table 3.5).
pub(crate) const EPR_MAX_VOLTAGE: Millivolts = EPR_FIXED_VOLTAGES[2];

/// The most current a PDO offers or a contract carries: 5 A, which needs a
/// 5 A cable (Table 3.1 note 2, Table 6.42).
pub(crate) const MAX_CURRENT: Milliamps = Milliamps(5000);
/// The current of a cable that says nothing else, and of USB Type-C at 3 A
/// (Table 6.42, Table 3.1).
pub(crate) const DEFAULT_CURRENT: Milliamps = Milliamps(3000);

/// The highest PDP of SPR, in W (Table 3.1).
pub(crate) const SPR_MAX_PDP: u8 = 100;
/// The highest PDP of EPR, in W (Table 3.5).
pub(crate) const EPR_MAX_PDP: u8 = 240;
/// Milliwatts in a watt, for PDP fields in 1 W units.
pub(crate) const MW_PER_W: u32 = 1000;

/// vPpsSmallStep: the largest step within a PPS APDO that is a small one
/// (Table 4.6).
pub(crate) const PPS_SMALL_STEP: Millivolts = Millivolts(500);
/// vAvsSmallStep: the largest step within an AVS APDO that is a small one
/// (Table 4.6).
pub(crate) const AVS_SMALL_STEP: Millivolts = Millivolts(1000);

/// The PDOs of an EPR_Source_Capabilities after the SPR part: positions 8 to
/// 11 (6.5.18).
pub(crate) const EPR_PDOS: usize = MAX_EPR_PDOS - MAX_SPR_PDOS;
/// The Object Position of the first EPR PDO (6.5.18, 6.4.2.1.5).
pub(crate) const FIRST_EPR_POSITION: u8 = MAX_SPR_PDOS as u8 + 1;

/// The unit of the voltages of Fixed, Variable and Battery PDOs: 50 mV
/// (Tables 6.8 to 6.12).
pub(crate) const FIXED_VOLTAGE_UNIT: u32 = 50;
/// The unit of the voltages of PPS and AVS APDOs: 100 mV (Tables 6.13 to
/// 6.17).
pub(crate) const APDO_VOLTAGE_UNIT: u32 = 100;
/// The unit of the Output Voltage of a PPS RDO: 20 mV (Table 6.21).
pub(crate) const PPS_RDO_VOLTAGE_UNIT: u32 = 20;
/// The unit of the Output Voltage field of an AVS RDO: 25 mV (Table 6.22).
pub(crate) const AVS_RDO_VOLTAGE_UNIT: u32 = 25;
/// The step of an AVS RDO's Output Voltage: 100 mV, its two lowest bits are
/// 0 (Table 6.22).
pub(crate) const AVS_RDO_VOLTAGE_STEP: u32 = 100;
/// The unit of Fixed and Variable currents in PDOs and RDOs and of the SPR
/// AVS APDO: 10 mA (Tables 6.8 to 6.12, 6.15, 6.19).
pub(crate) const CURRENT_UNIT_10MA: u32 = 10;
/// The unit of PPS currents and of the AVS RDO current: 50 mA (Tables 6.13,
/// 6.14, 6.21, 6.22).
pub(crate) const CURRENT_UNIT_50MA: u32 = 50;
/// The unit of Battery power in PDOs and RDOs: 250 mW (Table 6.11, Table
/// 6.20).
pub(crate) const POWER_UNIT_250MW: u32 = 250;

/// The VID of a device without one (6.1.5).
pub(crate) const NO_VID: u16 = 0xFFFF;

/// SenderResponseTimer, tSenderResponse (27-50 ms, Table 7.9): how long the
/// partner or a plug has to answer.
pub(crate) const SENDER_RESPONSE: Duration = Duration::from_millis(30);
/// tVDMBusy (50 ms at least, Table 7.9): the wait after a BUSY answer before
/// the Structured VDM request goes again (7.31.11.4).
pub(crate) const VDM_BUSY: Duration = Duration::from_millis(50);
/// ChunkingNotSupportedTimer, tChunkingNotSupported (40-50 ms, Table 7.9):
/// the wait before Not_Supported answers a chunk the engine cannot take.
pub(crate) const CHUNKING_NOT_SUPPORTED: Duration = Duration::from_millis(45);
/// VconnOnTimer, tVconnSourceTimeout (100-200 ms, Table 7.9): after the
/// Accept of a VCONN_Swap the new VCONN source's PS_RDY comes within it
/// (7.31.12.1).
pub(crate) const VCONN_SOURCE_TIMEOUT: Duration = Duration::from_millis(150);
/// tVCONNStable (USB Type-C, 50 ms at most): the plugs may need this long
/// after VCONN goes on.
pub(crate) const VCONN_STABLE: Duration = Duration::from_millis(50);
/// nHardResetCount (Table 7.11): Hard Resets after the first before giving
/// up (7.32.5).
pub(crate) const N_HARD_RESET_COUNT: u32 = 2;

/// tPSHardReset at most, in ms (25-35 ms, Table 7.9): from the Hard Reset to
/// the start of the way down.
pub(crate) const PS_HARD_RESET_MAX_MS: u64 = 35;
/// tSafe0V at most, in ms (Table 4.8): the way down to vSafe0V.
pub(crate) const SAFE_0V_MAX_MS: u64 = 650;
/// tSrcRecover in SPR Mode at most, in ms (0.66-1 s, Table 4.6): VBUS off.
pub(crate) const SRC_RECOVER_MAX_MS: u64 = 1000;
/// tSrcRecover in EPR Mode at most, in ms (1.085-1.425 s, Table 4.6).
pub(crate) const SRC_RECOVER_EPR_MAX_MS: u64 = 1425;
/// tSrcTurnOn at most, in ms (Table 4.6): the way up to vSafe5V.
pub(crate) const SRC_TURN_ON_MAX_MS: u64 = 275;
/// The way down of a Hard Reset at most: tPSHardReset and tSafe0V, 685 ms.
pub(crate) const HARD_RESET_DOWN_MAX_MS: u64 = PS_HARD_RESET_MAX_MS + SAFE_0V_MAX_MS;
/// A whole Hard Reset cycle in SPR at most: the way down, tSrcRecover and
/// tSrcTurnOn, 1960 ms.
pub(crate) const HARD_RESET_CYCLE_MAX_MS: u64 =
    HARD_RESET_DOWN_MAX_MS + SRC_RECOVER_MAX_MS + SRC_TURN_ON_MAX_MS;
/// A whole Hard Reset cycle after EPR Mode at most: as
/// `HARD_RESET_CYCLE_MAX_MS` with the EPR tSrcRecover, 2385 ms.
pub(crate) const HARD_RESET_CYCLE_EPR_MAX_MS: u64 =
    HARD_RESET_DOWN_MAX_MS + SRC_RECOVER_EPR_MAX_MS + SRC_TURN_ON_MAX_MS;

/// How long the engines' quiet states wait for the port before looking
/// around again; not a value of the spec.
pub(crate) const IDLE_WAIT: Duration = Duration::from_secs(1);
/// The timeout for taking a message that is already queued; not a value of
/// the spec.
pub(crate) const QUEUED: Duration = Duration::from_millis(1);
/// How often the VCONN source asks the plugs of an active cable for their
/// Status; not a value of the spec.
pub(crate) const CABLE_STATUS_POLL: Duration = Duration::from_secs(10);

/// The current in mA that `power_mw` gives at `voltage_mv`, rounded down:
/// PDP over voltage (4.1.3.2.4, Table 3.6).
pub(crate) const fn current_at(power_mw: u32, voltage_mv: u32) -> u32 {
    // mW * 1000 / mV = mA, in u64: no input overflows.
    (power_mw as u64 * 1000 / if voltage_mv == 0 { 1 } else { voltage_mv } as u64) as u32
}

/// The power in mW of `voltage_mv` at `current_ma`.
pub(crate) const fn power_of(voltage_mv: u32, current_ma: u32) -> u32 {
    (voltage_mv as u64 * current_ma as u64 / 1000) as u32
}
