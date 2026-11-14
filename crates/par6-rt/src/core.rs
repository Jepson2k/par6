//! The tick-loop assembly: [`RtCore`] wires the per-tick modules
//! (dispatch laws, homing FSM, error latch, e-stop debounce, timing
//! bands, EXEC playback) over a [`DriverBus`] in the \[OURS\] phase order
//! — measure-then-command within one tick:
//!
//! 1. `begin_tick` — advance the bus time base
//! 2. GPIO read + debounce (e-stop condition)
//! 3. loop-timing stats → degradation bands
//! 4. boot one-shots (tick-8 selfcheck + IDLE request, vendor config
//!    re-sends at ticks 50/150/300)
//! 5. at most ONE external command (via the [`CommandSource`] seam)
//! 6. RX drain → state pipeline (motor arrays → joint derivation →
//!    filtered history)
//! 7. freshness / reconnect / error checks → reactions (DISABLED,
//!    ACTIVE_ERROR, homing abort, auto ACTIVE_ERROR→IDLE recovery)
//! 8. mode dispatch (setpoint law → commit) → single TX per joint +
//!    gripper slot + telemetry poll slot
//! 9. clear-sequence settle countdown
//! 10. snapshot publish (triple buffer)
//!
//! [`RtCore::tick`] is the TESTABLE core: time enters only as the
//! caller-supplied measured period, so tests drive virtual ticks
//! deterministically. The thin real-time wrapper (absolute-deadline
//! `clock_nanosleep`, SCHED_FIFO) lives in [`crate::rt`].
//!
//! Everything on the tick path is preallocated in [`RtCore::new`];
//! `tick` allocates nothing (asserted by the counting-allocator test).

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Instant;

use par6_bus::spectral::codec::Note;
use par6_bus::spectral::{torque_to_ma_factor, JointConversion};
use par6_bus::{
    BusError, BusState, DriverBus, Fault, Freshness, GripperCommand, JointCommand, NodeId, Pack,
    PollAction,
};
use par6_config::{CollisionMode, ConfigBundle, ControlMode, KtSource, LimitMode, MAX_IO_LINES};

use crate::collision::{CollisionMonitor, MomentumObserver};
use crate::dispatch::{self, CommandMirror, JointSetpoint};
use crate::errors::{ErrorManager, CLEAR_SETTLE_S};
use crate::exec::{ExecPlayback, ExecTick};
use crate::gpio::{Debouncer, DigitalIo, EstopGpio, EstopMonitor};
use crate::gravity::GravityModel;
use crate::gripper_gate::GripperGate;
use crate::gripper_settle::GripperSettle;
use crate::homing::{HomingSystem, SeqStatus};
use crate::hooks::{
    CommandSource, FlashMarker, ForwardKin, JogEngine, RtCommand, SettlePolicy, StreamTracker,
};
use crate::oscillation::{RingGuard, CALM_GAIN_SHARE, HOLD_CYCLE, LOOP_RING};
use crate::range::DriveRanges;
use crate::ring::SampleConsumer;
use crate::snapshot::{snapshot_channel, SnapshotReader, SnapshotWriter};
use crate::state::{
    ArmState, ErrorCode, HomingJointStatus, JogStatus, Mode, StateSnapshot, StreamStatus,
    StreamSubstate, TickProfile, TICK_PHASES,
};
use crate::timing::{LoopHealth, LoopTiming};
use crate::MAX_JOINTS;

/// The `boot_configure` arguments, retained for a live bus swap.
struct BootConfig {
    robot: par6_config::RobotConfig,
    /// The fitted tool, driven or not: the simulator carries its mass.
    tool: Option<par6_config::ToolConfig>,
    config_repeats: u8,
}

/// Boot one-shot: bus-scan selfcheck, then request IDLE (exit BOOTING)
/// \[s\].
///
/// The wait is for the scan's RTR pings to have been ANSWERED, which is
/// wire time, not loop iterations — a count would shrink it below a CAN
/// round trip at a fast tick and latch `CAN_LOST` on drives that simply
/// had not replied yet.
/// Executor velocity below which a releasing stream counts as stopped
/// \[rad/s\]. Not an exact zero: the release runs Ruckig's velocity
/// interface, whose ramp can approach zero asymptotically, and an
/// equality test there leaves STREAM open forever on an arm that has
/// visibly stopped.
const STREAM_REST_RAD_S: f64 = 1e-9;
/// A shaped target is carried along its velocity at most this many ticks
/// past the one it was produced for: its producer is a tick or two behind,
/// and one that has fallen further behind is not guessed for.
const STREAM_CARRY_TICKS: u64 = 3;
/// The arm became homed: a rising chord, G5 B5 D6 G6.
const TUNE_HOMED: [Note; 4] = [
    Note { hz: 784, ms: 90 },
    Note { hz: 988, ms: 90 },
    Note { hz: 1175, ms: 90 },
    Note { hz: 1568, ms: 220 },
];
/// A fault latched: A4, a breath, then a longer E4.
const TUNE_FAULT: [Note; 3] = [
    Note { hz: 440, ms: 180 },
    Note { hz: 0, ms: 60 },
    Note { hz: 330, ms: 360 },
];
/// How far a joint may wander and still count as stopped for a released
/// JOG or STREAM to hand over to IDLE \[rad\], and how long it must stay
/// inside that band \[s\].
///
/// Displacement, not speed. The ramp reaching zero says nothing about
/// the plant, which lags it by whatever its velocity loop still carries,
/// and IDLE drives nothing — so an arm handed over while it is still
/// travelling freewheels on its momentum, when the position law holding
/// the ramp's rest point was what should have braked it. But a drive
/// holding a position rings around it without going anywhere, and a
/// speed threshold reads that ring as motion for as long as it lasts:
/// traced on the sim rig, a held setpoint sustains a 1.8 degree swing at
/// 5 Hz and ±0.38 rad/s that never decays, and a mode waiting for slow
/// joints waits for good while whatever was waiting on the arm times
/// out. Whether the arm is still TRAVELLING is a question about where it
/// has been, not how fast it is going this instant. The band is wider
/// than that ring and narrower than the ground a coasting arm covers in
/// the window, and the window restarts the moment a joint leaves it —
/// the same displacement plateau the homing detector reads a stall
/// from.
const RELEASE_REST_BAND_RAD: f64 = 0.05;

/// How far a joint may stand from the target it was held on and still be
/// taken back onto it \[rad\]: the offset a loaded position loop settles
/// at. A joint further off was let go of meanwhile, and commanding it back
/// to the target would be a lunge.
const HELD_TARGET_BAND_RAD: f64 = 0.01;
const RELEASE_REST_WINDOW_S: f64 = 0.2;

/// Wait from a bus coming up to its selfcheck scan \[s\].
pub const BOOT_SELFCHECK_S: f64 = 0.032;
/// Settling time between a boot-time link cycle and the re-scan that
/// judges it \[s\]: the interface comes back up, the first stored-config
/// shot (0.2 s) reaches the drives, and their replies fill the roll.
const LINK_RECOVERY_SETTLE_S: f64 = 0.5;
/// Clear_Error frame repeats per faulted node during the clear sequence.
const CLEAR_ERROR_REPEATS: u8 = 3;
/// Ticks from a bus coming up to the clear of every drive. A Clear_Error
/// does not feed a drive's watchdog and a command does not clear a trip,
/// so the clear has to land after one tick of commands has restarted
/// every timer; a drive still tripped from the silence before it would
/// trip again.
const BOOT_CLEAR_TICKS: u64 = 2;
/// EXEC link watchdog: heartbeat silence while samples pending that
/// latches `EXEC_LINK_LOST` \[s\].
pub const EXEC_HEARTBEAT_TIMEOUT_S: f64 = 0.5;
/// First-order EMA coefficient for the `*_filtered` measured-state
/// mirrors (light smoothing for telemetry/external-torque estimation).
const MEAS_FILTER_ALPHA: f64 = 0.2;
/// The configured shutdown retreat, resolved to ticks and a limit
/// fraction at boot. `Copy`, so the exit path allocates nothing.
#[derive(Debug, Clone, Copy)]
struct ShutdownPark {
    enabled: bool,
    tolerance_rad: f64,
    timeout_ticks: u32,
    target: [f64; MAX_JOINTS],
    /// Per joint, the fraction of its STREAM velocity limit that is the
    /// configured retreat speed, capped at 1. One shared fraction — the
    /// wrists' — left the shoulder crawling at 3 deg/s and timing out
    /// short of its endstop (2026-09-23).
    speed_fractions: [f64; MAX_JOINTS],
    saved_scale: (f64, f64),
    running: bool,
    /// The stream tracker's normal (soft) clamp, restored when the
    /// retreat ends.
    soft_bounds: ([f64; MAX_JOINTS], [f64; MAX_JOINTS]),
    /// The clamp the retreat runs under: each joint's travel, so one
    /// parked on its homing endstop can reach it.
    hard_bounds: ([f64; MAX_JOINTS], [f64; MAX_JOINTS]),
}

impl ShutdownPark {
    fn from_config(robot: &par6_config::RobotConfig) -> Self {
        let cfg = &robot.shutdown;
        let mut target = [0.0; MAX_JOINTS];
        for (t, q) in target.iter_mut().zip(robot.safe_park_q()) {
            *t = q;
        }
        let mut soft = ([0.0; MAX_JOINTS], [0.0; MAX_JOINTS]);
        let mut hard = ([0.0; MAX_JOINTS], [0.0; MAX_JOINTS]);
        for (i, j) in robot.joints.iter().enumerate().take(MAX_JOINTS) {
            soft.0[i] = j.limits.soft_min_rad;
            soft.1[i] = j.limits.soft_max_rad;
            (hard.0[i], hard.1[i]) = j.limits.travel_rad();
        }
        let mut speed_fractions = [1.0; MAX_JOINTS];
        for (f, j) in speed_fractions.iter_mut().zip(&robot.joints) {
            *f = (cfg.velocity_limit_rad_s / j.limits.for_mode(LimitMode::Stream).velocity_rad_s)
                .min(1.0);
        }
        Self {
            enabled: cfg.safe_park,
            tolerance_rad: cfg.tolerance_rad,
            timeout_ticks: robot.ticks(cfg.timeout_s).max(1),
            target,
            speed_fractions,
            saved_scale: (1.0, 1.0),
            running: false,
            soft_bounds: soft,
            hard_bounds: hard,
        }
    }
}

/// Measured-speed band \[rad/s\] under which every joint counts as at
/// rest for the shutdown exit path. Above encoder quantization noise,
/// far below any commanded motion.
const SHUTDOWN_REST_RAD_S: f64 = 0.02;
/// One profiler lap: the time since the previous mark into `laps[i]`,
/// saturated at `u32::MAX` ns (4.3 s — no tick phase is longer).
#[inline]
fn lap(mark: &mut Option<Instant>, laps: &mut [u32; TICK_PHASES], i: usize) {
    if let Some(m) = mark {
        let now = Instant::now();
        laps[i] = u32::try_from(now.duration_since(*m).as_nanos()).unwrap_or(u32::MAX);
        *m = now;
    }
}

/// Settling time between a rescan's last ping and its epoch bump \[s\]:
/// two reply round trips.
///
/// Round trips are wire time, so the binding case is the FASTEST tick,
/// not the slowest — four fixed ticks is two round trips at 250 Hz and
/// less than one past a kilohertz.
const SCAN_SETTLE_S: f64 = 0.016;
/// Gripper slot index in per-joint error keys (`J6:` = the gripper node).
const GRIPPER_ERR_IDX: u8 = MAX_JOINTS as u8;
/// Minimum spacing between two bus-fault log lines from the RT thread
/// \[s\] (see [`FaultLog`]).
const BUS_FAULT_LOG_PERIOD_S: f64 = 1.0;

/// Rate limiter for one RT-thread failure log site: the first failure
/// after a healthy tick is logged, then at most one line per
/// [`BUS_FAULT_LOG_PERIOD_S`] until the site succeeds again.
///
/// A bus failure is permanent while the link is down (`send`/`recv` map
/// ENETDOWN/ENOBUFS straight to `LinkDown`/`TxQueueFull`) and the tick
/// keeps commanding through `ACTIVE_ERROR`, so an ungated `warn!` takes
/// the logger's writer lock and issues a `write(2)` on EVERY tick of a
/// SCHED_FIFO 99 thread. Under systemd that fd is a pipe to journald: a
/// stalled reader then blocks the tick loop instead of degrading it, and
/// even when it does not, the per-tick syscall pushes p99 into the
/// critical band and latches `LOOP_CRITICAL` against the wrong subsystem.
#[derive(Debug)]
struct FaultLog {
    period_ticks: u64,
    /// Tick of the last emitted line; `None` while the site is healthy.
    last: Option<u64>,
    suppressed: u32,
}

impl FaultLog {
    fn new(period_ticks: u64) -> Self {
        Self {
            period_ticks,
            last: None,
            suppressed: 0,
        }
    }

    /// Whether this failure may be logged now, and how many failures were
    /// suppressed since the previous line.
    fn admit(&mut self, tick: u64) -> Option<u32> {
        match self.last {
            Some(last) if tick.saturating_sub(last) < self.period_ticks => {
                self.suppressed = self.suppressed.saturating_add(1);
                None
            }
            _ => {
                self.last = Some(tick);
                Some(std::mem::take(&mut self.suppressed))
            }
        }
    }

    /// The site succeeded: the next failure is a fresh edge.
    fn healthy(&mut self) {
        self.last = None;
        self.suppressed = 0;
    }
}

/// The three bus-failure log sites on the tick path, throttled
/// independently so a permanent TX fault cannot hide a new RX one.
#[derive(Debug)]
struct BusFaultLogs {
    rx: FaultLog,
    joint_tx: FaultLog,
    gripper_tx: FaultLog,
}

impl BusFaultLogs {
    fn new(period_ticks: u64) -> Self {
        Self {
            rx: FaultLog::new(period_ticks),
            joint_tx: FaultLog::new(period_ticks),
            gripper_tx: FaultLog::new(period_ticks),
        }
    }
}

/// Per-joint torque-scale inputs, kept so the boot kt resolution can
/// rebuild [`RtCore::torque_ma_factor`] around a driver-reported kt.
#[derive(Debug, Clone, Copy)]
struct TorqueCal {
    gear_ratio: f64,
    gear_efficiency: f64,
    kt_nm_a: f64,
    dir: u8,
}

impl TorqueCal {
    fn factor(&self, kt_nm_a: f64) -> f64 {
        torque_to_ma_factor(self.gear_ratio, self.gear_efficiency, kt_nm_a, self.dir)
    }
}

/// Why a mode request was refused (logged; requests are fire-and-forget).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GateRefusal {
    /// The transition table forbids `from → to`.
    InvalidTransition,
    /// Target requires `state == ENABLED`.
    NotEnabled,
    /// Target requires an empty hard-error latch.
    ErrorsActive,
    /// Target is a motion mode and the robot is not homed (also raises
    /// the `NOT_HOMED` warning).
    NotHomed,
    /// FLASHING requires a prior human park assertion.
    ParkAssertionRequired,
    /// The mode's output law is not implemented yet (HAND_GUIDING,
    /// IMPEDANCE) — explicit refusal, never a silent no-op mode.
    NotImplemented,
}

/// How long a completed homing waits for every drive to confirm its range
/// \[s\]: four range sweeps at the shipped rate.
const RANGES_CONFIRM_S: f64 = 2.0;

/// The latch key one drive fault bit is held under.
///
/// Exhaustive on purpose: [`par6_bus::Fault`] is the single list of bits
/// the drives report, so a new one cannot reach a client's label without
/// also being latched here.
fn latch_key(fault: Fault) -> ErrorCode {
    match fault {
        Fault::Temperature => ErrorCode::Temperature,
        Fault::Encoder => ErrorCode::Encoder,
        Fault::Vbus => ErrorCode::Vbus,
        Fault::Driver => ErrorCode::Driver,
        Fault::Velocity => ErrorCode::Velocity,
        Fault::Current => ErrorCode::Current,
        Fault::EstopMotor => ErrorCode::EstopMotor,
        Fault::Watchdog => ErrorCode::Watchdog,
        Fault::Range => ErrorCode::JointRange,
        // A drive on the other product's firmware drives nothing: to the
        // arm, a drive that does not work.
        Fault::WrongProduct => ErrorCode::Driver,
    }
}

/// Bitmask of the joints a per-joint speed array actually drives.
fn joint_mask(speeds: &[f64; MAX_JOINTS]) -> u8 {
    let mut mask = 0u8;
    for (i, v) in speeds.iter().enumerate() {
        if *v != 0.0 {
            mask |= 1 << i;
        }
    }
    mask
}

/// Per-tick coefficient of a first-order low-pass at *cutoff_hz*, or 0
/// when the filter is off.
///
/// `y += alpha · (x − y)` with `alpha = dt / (dt + 1/(2π·fc))`. A cutoff
/// at or above the Nyquist of the tick rate cannot filter anything, so it
/// is reported as off rather than as an alpha of ~1 that pretends to.
fn lowpass_alpha(cutoff_hz: f64, dt: f64) -> f64 {
    if cutoff_hz <= 0.0 || cutoff_hz >= 0.5 / dt {
        return 0.0;
    }
    let tau = 1.0 / (2.0 * std::f64::consts::PI * cutoff_hz);
    dt / (dt + tau)
}

/// Construction failure.
#[derive(Debug, thiserror::Error)]
pub enum CoreError {
    /// The robot config's joint count does not match the fixed RT
    /// dimension.
    #[error("robot config has {got} joints; par6-rt is dimensioned for {expected}")]
    JointCount {
        /// Joints in the config.
        got: usize,
        /// Compile-time RT dimension ([`MAX_JOINTS`]).
        expected: usize,
    },
    /// Bus boot configuration failed.
    #[error("bus boot configuration failed: {0}")]
    Bus(#[from] BusError),
    /// A simulator cannot stand in while the bus is silent for a flash.
    #[error("the bus is silent for flashing")]
    Flashing,
}

/// The arm a simulator is standing in for: its bus, the frames that hold
/// it where it stands, and what the core knew of it.
///
/// A drive stops its motor once nothing has commanded it for
/// `watchdog_timeout_ms`, and an arm let go of falls. So the owner calls
/// [`Self::keep`] once per tick period for as long as the simulator runs,
/// from a thread the simulator cannot stall, and hands the arm back with
/// [`RtCore::resume`].
pub struct HeldArm<B> {
    bus: B,
    tick: u64,
    state: BusState,
    hold: [JointCommand; MAX_JOINTS],
    gripper: GripperCommand,
    /// Where each joint is held \[rad\]; NaN for one held by speed alone.
    target: [f64; MAX_JOINTS],
    /// Limp by a protective stop, and left limp.
    limp: bool,
    conv: [JointConversion; MAX_JOINTS],
    sector_done: [bool; MAX_JOINTS],
    ranges: DriveRanges,
    ranges_due: Option<u64>,
    homed: bool,
    arm_state: ArmState,
    gripper_gate: GripperGate,
    bus_booted_at: u64,
    config_repush_armed_at: u64,
    node_of: [NodeId; MAX_JOINTS],
    bus_faults: FaultLog,
    /// A drive of the held arm reported a fault, said once.
    drive_fault_logged: bool,
    /// What took the arm's reference while it was held, for the core to
    /// latch when it takes the arm back.
    lost: Option<(u8, ErrorCode)>,
}

impl<B: DriverBus> HeldArm<B> {
    /// One tick period's hold: the same frames, the drives' replies read,
    /// the telemetry poll. Nothing else reaches the arm — no
    /// configuration, no clear, no range. Allocates nothing.
    pub fn keep(&mut self) {
        self.tick += 1;
        self.bus.begin_tick(self.tick);
        let rx = self.bus.drain_rx(&mut self.state).map(drop);
        let joints = self.bus.send_joint_commands(&self.hold);
        let gripper = self.bus.send_gripper(&self.gripper);
        let poll = self.bus.poll_step();
        match rx.and(joints).and(gripper).and(poll) {
            Ok(()) => self.bus_faults.healthy(),
            Err(e) => {
                if let Some(n) = self.bus_faults.admit(self.tick) {
                    log::warn!("the held arm's bus failed: {e} (+{n} suppressed)");
                }
            }
        }
        // A drive that restarted counts from another zero, and one gone
        // quiet may come back so: the position its frame holds is then no
        // longer where the joint stands. The reference goes, as it does
        // when the core drives the arm, and every joint is held by speed.
        let restarted = self
            .ranges
            .watch(&self.state.nodes)
            .map(|j| (j, ErrorCode::RangeLost));
        let quiet = self
            .node_of
            .iter()
            .position(|node| self.bus.freshness(*node) == Freshness::Lost)
            .map(|j| (j, ErrorCode::CanLost));
        if let (true, Some((j, code))) = (self.homed, restarted.or(quiet)) {
            self.homed = false;
            self.lost = Some((j as u8, code));
            self.target = [f64::NAN; MAX_JOINTS];
            for frame in self.hold.iter_mut().filter(|f| f.vel.is_some()) {
                *frame = JointCommand::velocity(0, 0);
            }
            log::warn!(
                "J{}: its drive restarted or went quiet while the simulator stood in: homing \
                 invalidated",
                j + 1
            );
        }
        if !self.drive_fault_logged {
            let faulted = self
                .node_of
                .iter()
                .position(|node| self.state.nodes[usize::from(*node)].live_error_bit);
            if let Some(j) = faulted {
                self.drive_fault_logged = true;
                log::warn!(
                    "J{}: its drive reports a fault while the simulator stands in; the joint \
                     may no longer be held",
                    j + 1
                );
            }
        }
    }
}

/// The pluggable seams [`RtCore`] runs on. `par6d` wires the real
/// engines (par6-motion, Pinocchio FK, GPIO chips, command-plane queue);
/// tests and the sim runtime use the built-ins from [`crate::hooks`],
/// [`crate::gravity`], [`crate::gpio`].
pub struct RtHooks {
    /// Gravity model G(q) (computed every tick, published always).
    pub gravity: Box<dyn GravityModel>,
    /// Jog ramp engine.
    pub jog: Box<dyn JogEngine>,
    /// Streaming target tracker (rate limiter) for joint-space targets.
    pub stream: Box<dyn StreamTracker>,
    /// Tracker for targets that arrive already rate-limited
    /// ([`StreamSetpoint::shaped`]) — clamps to the soft limits and
    /// commands what it was given, without re-planning it.
    pub stream_shaped: Box<dyn StreamTracker>,
    /// EXEC completion policy.
    pub settle: Box<dyn SettlePolicy>,
    /// ESTOP_1 GPIO line.
    pub estop: Box<dyn EstopGpio>,
    /// The box's general-purpose digital lines (`[io]` config).
    pub io: Box<dyn DigitalIo>,
    /// FLASHING-exit flash marker.
    pub flash: Box<dyn FlashMarker>,
    /// External command intake (one consumed per tick).
    pub commands: Box<dyn CommandSource>,
    /// TCP forward kinematics for the snapshot.
    pub fk: Box<dyn ForwardKin>,
    /// Consumer half of the planner sample ring.
    pub samples: SampleConsumer,
}

/// Command-plane handle feeding the EXEC link watchdog. Cloneable and
/// wait-free; call [`feed`](Self::feed) at ≥the heartbeat rate while an
/// EXEC program is queued.
#[derive(Debug, Clone)]
pub struct ExecHeartbeat {
    flag: Arc<AtomicBool>,
}

impl ExecHeartbeat {
    /// Mark the link alive for this heartbeat period.
    pub fn feed(&self) {
        self.flag.store(true, Ordering::Relaxed);
    }

    /// A heartbeat no watchdog consumes — for driving planning machinery
    /// outside a running RT core (offline preview).
    pub fn unmonitored() -> Self {
        Self {
            flag: Arc::new(AtomicBool::new(false)),
        }
    }
}

/// One streamed setpoint: where to go, and how hard to push getting there.
///
/// The fractions ride with the target rather than being separate commands
/// because a stream is latest-wins — a speed sent out of band could be
/// applied to a target that was already superseded.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StreamSetpoint {
    /// Joint-position target \[rad\].
    pub q: [f64; MAX_JOINTS],
    /// Velocity fraction of the STREAM limits, in `(0, 1]`.
    pub speed: f64,
    /// Acceleration fraction of the STREAM limits, in `(0, 1]`.
    pub accel: f64,
    /// Whether this target already sits on a rate-limited profile and
    /// must be tracked as given rather than re-planned.
    ///
    /// A cartesian stream is limited in CARTESIAN space, upstream: the
    /// tool path is the thing being held to, and joint limits are met by
    /// slowing the whole move along it. Re-planning those targets here
    /// would give each joint its own time-optimal route to its own
    /// target-at-rest, which is precisely the joint-space interpolation
    /// the cartesian limiter exists to avoid — the tool would leave the
    /// line. Such a setpoint goes to a clamp-only tracker instead, so
    /// the soft limits still bind and nothing reshapes the path.
    pub shaped: bool,
    /// For a shaped target: the joint velocity its profile carries there
    /// \[rad/s\], and the control tick it is the target for.
    ///
    /// A shaped stream is stepped off the RT thread, once for every tick
    /// it sees pass, so its targets arrive a tick or two late and
    /// unevenly: none in one tick, two ticks' worth in the next. Commanded
    /// as they land, a steady move reached the drives as stop, go, go
    /// twice as fast. The RT carries each target along its velocity to the
    /// tick it is commanding, so what the drives get advances evenly.
    /// `tick` 0 is an unstamped target, commanded as it is.
    pub qd: [f64; MAX_JOINTS],
    /// See [`Self::qd`].
    pub tick: u64,
}

impl Default for StreamSetpoint {
    fn default() -> Self {
        Self {
            q: [0.0; MAX_JOINTS],
            speed: 1.0,
            accel: 1.0,
            shaped: false,
            qd: [0.0; MAX_JOINTS],
            tick: 0,
        }
    }
}

/// Command-plane handle for streaming setpoints: latest-wins slot (the
/// RT applies only the newest target per tick; superseded targets count
/// toward the published discard percentage).
pub struct StreamInput {
    writer: SnapshotWriter<StreamSetpoint>,
    sent: Arc<AtomicU64>,
}

impl StreamInput {
    /// Publish a new setpoint.
    pub fn send(&mut self, setpoint: &StreamSetpoint) {
        self.writer.publish(setpoint);
        self.sent.fetch_add(1, Ordering::Relaxed);
    }
}

/// The non-RT halves of the core's channels, handed to `par6d` wiring.
pub struct RtHandles {
    /// Reader half of the per-tick state snapshot (command plane).
    pub snapshots: SnapshotReader<StateSnapshot>,
    /// EXEC link heartbeat feeder.
    pub heartbeat: ExecHeartbeat,
    /// Streaming setpoint input.
    pub stream: StreamInput,
}

/// The RT core: all per-tick state, preallocated. Generic over the bus
/// backend so the identical loop runs on SocketCAN, the closed-loop sim,
/// and the loopback used by tests.
pub struct RtCore<B: DriverBus> {
    dt: f64,
    tick: u64,
    bus: B,
    bus_state: BusState,

    // Per-joint wire conversion + calibration.
    conv: [JointConversion; MAX_JOINTS],
    sector_done: [bool; MAX_JOINTS],
    /// Tick the ACTIVE bus was brought up at; the boot one-shots are
    /// measured from here so a live backend swap re-runs them.
    bus_booted_at: u64,
    /// The tick the clear of every drive goes out on.
    drive_clear_at: Option<u64>,
    /// First tick a drive-reported fault latches again. Every drive comes
    /// up with its watchdog tripped by the silence before the loop ran
    /// (the previous run's exit, the boot probes), and that trip is the
    /// clear's to remove, not an error to latch.
    drive_faults_from: u64,
    /// Tick the 50/150/300 config-shot schedule counts from: the bus
    /// boot, or the last FLASHING exit (which must not reset
    /// `bus_booted_at` — the selfcheck already ran).
    config_repush_armed_at: u64,
    /// What `boot_configure` needs, kept so a bus swapped in later is
    /// configured exactly as the one opened at startup was.
    boot: BootConfig,
    torque_ma_factor: [f64; MAX_JOINTS],
    torque_slew: dispatch::TorqueSlew,
    torque_cal: [TorqueCal; MAX_JOINTS],
    /// `kt_source = "auto"`: adopt the drivers' own kt at the boot
    /// one-shot, before anything can be enabled.
    kt_auto: bool,
    node_of: [NodeId; MAX_JOINTS],
    gripper_node: NodeId,
    has_can_gripper: bool,
    jog_pack: Pack,

    // Seams.
    gravity: Box<dyn GravityModel>,
    /// The declared payload, `(mass, com, inertia)`, as the last
    /// `SetPayload` gave it.
    payload: (f64, [f64; 3], Option<[f64; 6]>),
    gravity_scale: [f64; MAX_JOINTS],
    jog: Box<dyn JogEngine>,
    stream: Box<dyn StreamTracker>,
    stream_shaped: Box<dyn StreamTracker>,
    exec: ExecPlayback,
    estop: EstopMonitor,
    io: Box<dyn DigitalIo>,
    /// Debounced input levels then driven output levels, in `[io]`
    /// order — the snapshot's `io_lines` layout, kept here so the
    /// publish is a copy.
    io_lines: [u8; MAX_IO_LINES],
    io_debounce: [Debouncer; MAX_IO_LINES],
    n_io_inputs: usize,
    n_io_outputs: usize,
    /// An output level changed and has not reached the pins yet. The
    /// vendor re-drives every output every tick; a level that did not
    /// move is the same pin state either way, and skipping it keeps an
    /// idle box off the ioctl path entirely.
    io_out_dirty: bool,
    flash: Box<dyn FlashMarker>,
    commands: Box<dyn CommandSource>,
    fk: Box<dyn ForwardKin>,

    // Subsystems.
    homing: HomingSystem,
    /// `homing.reference_check_nm`: per-joint bound on the mean holding
    /// residual over the sequence's final hold; empty disables.
    ref_check_nm: Vec<f64>,
    ref_check_sum: [f64; MAX_JOINTS],
    ref_check_n: u32,
    /// One link cycle per bus life: a boot scan that finds nobody cycles
    /// the interface once and re-scans; a second silence is a fault.
    link_recovered: bool,
    /// Held in BOOTING after the selfcheck: on a real bus the gripper
    /// drive reports a tool the runtime has not fitted. The second flag
    /// keeps the log to one line per hold.
    tool_hold: bool,
    tool_hold_logged: bool,
    /// Until when a gripper drive that has not yet said which tool it is
    /// gets to answer before it is taken to say nothing.
    tool_hold_until: u64,
    errors: ErrorManager,
    timing: LoopTiming,
    bus_faults: BusFaultLogs,

    // Bus-failure accounting: the backend PROPAGATES send/drain errors
    // and the tick loop counts every one into the published loop stats.
    // Consecutive-failure streaks drive the disconnect latch below.
    bus_tx_failures: u32,
    /// Scheduling setup outcome recorded by the run loop (SCHED_FIFO
    /// applied, CPU pinned) — published through `LoopStats`.
    rt_fifo: bool,
    rt_pinned: bool,
    /// Per-node self-heal one-shot (indexed by error index): armed while
    /// the node is fresh, fired once when it goes stale/lost, re-armed on
    /// recovery.
    self_heal_armed: [bool; crate::NUM_NODES],
    bus_rx_failures: u32,
    /// Stored-config re-sends the bus refused; see `resend_config`.
    config_resend_failures: u32,
    /// The residual of the last strict-settle fault (`ExecSettleTimeout`).
    settle_residual_rad: f64,
    /// Nodes still owed a stored-config push: a shot's nodes, pushed one
    /// per tick, and refused pushes, retried from `config_resend_retry_at`.
    config_resend_pending: u16,
    /// No push before this tick. A refusal means the kernel's TX queue is
    /// full; a retry on the next tick lands on the same full queue and
    /// keeps it full, which refuses the joint commands too (a node with a
    /// ripple table re-pushed every tick held the arm's queue full for
    /// good). One retry per lost window: a link that has not drained by
    /// then latches CAN_LOST on its TX streak anyway.
    config_resend_retry_at: u64,
    /// Ticks after arming at which the full stored-config shots run
    /// (`bus.config_resend_offsets_s`).
    config_resend_ticks: Vec<u64>,
    /// Bus-off events already reacted to (`LinkHealth::bus_off_events`).
    bus_off_events_seen: u32,
    tx_fail_streak: u32,
    gripper_tx_fail_streak: u32,
    /// Consecutive failed ticks after which a TX streak latches the
    /// per-node disconnect errors — the freshness lost window, so an
    /// outbound-dead link disables on the same clock as a silent one.
    tx_fault_latch_ticks: u32,
    /// How long a completed homing waits for every drive to confirm its
    /// range \[ticks\].
    ranges_confirm_ticks: u32,

    // State-machine variables: mode, state, homed, errors.
    mode: Mode,
    state: ArmState,
    enable_seq: u64,
    homed: bool,
    /// The drive that plays the cues and how loud \[mA\], and whether the
    /// arm was homed and faulted when they were last judged: nothing
    /// before the first judgement, so an arm taken over homed says nothing.
    sound: Option<(NodeId, u16)>,
    cued: Option<(bool, bool)>,
    soft_estop: bool,
    hw_estop: bool,
    /// Whether an e-stop stood on the previous tick, so the jaws are
    /// halted once on its rising edge.
    estop_standing: bool,
    park_asserted: bool,
    gravity_comp: bool,
    not_homed_refused: bool,
    /// The joint range each drive enforces; see [`crate::range`].
    ranges: DriveRanges,
    /// Homing completed and waits, until this tick, for every drive to
    /// confirm its range before the arm counts as homed.
    ranges_due: Option<u64>,

    // Measured state pipeline.
    q: [f64; MAX_JOINTS],
    qd: [f64; MAX_JOINTS],
    tau: [f64; MAX_JOINTS],
    q_filt: [f64; MAX_JOINTS],
    qd_filt: [f64; MAX_JOINTS],
    tau_filt: [f64; MAX_JOINTS],
    /// External torque estimate \[Nm\], measured minus model: the
    /// collision observer's while it runs, else [`Self::tau_static`]. What
    /// a hand pushing the arm looks like in the torque domain.
    tau_ext: [f64; MAX_JOINTS],
    /// Filtered measured torque minus the model's gravity torque: the
    /// estimate at rest, which the post-homing reference check sums.
    tau_static: [f64; MAX_JOINTS],
    filters_seeded: bool,
    observer: MomentumObserver,
    collision: CollisionMonitor,
    /// Flips of each joint's reported speed, which a ringing loop makes.
    ring: RingGuard,
    /// Swings of each held joint's current, which a limit cycle makes.
    hold_cycle: RingGuard,
    /// Joints a ring dropped to calmer gains, until the clear restores them.
    calmed: [bool; MAX_JOINTS],
    /// The observer's model terms this tick: `M(q)·q̇` and `C(q,q̇)ᵀ·q̇`.
    momentum: [f64; MAX_JOINTS],
    coriolis: [f64; MAX_JOINTS],

    // Per-tick compute buffers.
    g: [f64; MAX_JOINTS],
    setpoints: [JointSetpoint; MAX_JOINTS],
    cmds: [JointCommand; MAX_JOINTS],
    mirror: CommandMirror,
    q_target: [f64; MAX_JOINTS],
    qd_target: [f64; MAX_JOINTS],
    scratch_q: [f64; MAX_JOINTS],
    scratch_qd: [f64; MAX_JOINTS],
    scratch_tau: [f64; MAX_JOINTS],
    gripper_gate: GripperGate,
    gripper_settle: GripperSettle,
    calibrate_pending: bool,
    homing_gcmd: GripperCommand,

    // Jog live state.
    jog_active: bool,
    /// A `JogRelease` is ramping down. JOG outlives the command until
    /// the engine reaches rest, then the mode goes.
    jog_released: bool,
    /// A `StreamRelease` is braking to rest. STREAM outlives it the same
    /// way JOG outlives a release.
    stream_released: bool,
    /// The pose the stillness window is measured from, re-seeded
    /// whenever a joint leaves [`RELEASE_REST_BAND_RAD`] of it.
    release_rest_ref: Option<[f64; MAX_JOINTS]>,
    /// Consecutive ticks with every joint inside that band, against
    /// `release_rest_needed` ([`RELEASE_REST_WINDOW_S`] in ticks).
    release_rest_streak: u32,
    /// Each joint's position generation at the last rest check: a tick
    /// without a new encoder reading on every joint restarts the rest
    /// window, since a cached position does not move whatever the arm does.
    release_rest_generation: [u64; MAX_JOINTS],
    release_rest_needed: u32,
    jog_joints: u8,
    jog_blocked: u16,

    // EXEC link watchdog.
    heartbeat: Arc<AtomicBool>,
    hb_silence: u32,
    hb_timeout_ticks: u32,

    // Streaming.
    stream_rx: SnapshotReader<StreamSetpoint>,
    /// Which tracker is live: the clamp-only one while shaped setpoints
    /// are arriving, the rate limiter otherwise.
    stream_is_shaped: bool,
    /// The joint target the live tracker last commanded, so a handover
    /// between the two starts where the arm was actually sent.
    stream_commanded: [f64; MAX_JOINTS],
    /// The newest shaped target, its velocity and the tick it is for;
    /// tick 0 once the trackers were anchored anywhere else, so a target
    /// from before is not carried on from there.
    stream_carry: ([f64; MAX_JOINTS], [f64; MAX_JOINTS], u64),
    /// Fractions currently applied to the streaming executor's limits.
    stream_scale: (f64, f64),
    /// Acceleration fraction currently applied to the jog engine.
    jog_accel_scale: f64,
    stream_sent: Arc<AtomicU64>,
    stream_last_rx_tick: u64,
    stream_timeout_ticks: u32,
    stream_window_ticks: u32,
    stream_window_pos: u32,
    stream_window_applied: u32,
    stream_sent_base: u64,
    stream_success: f32,
    stream_discard: f32,
    /// Command low-pass coefficient per tick; 0 = the filter is off.
    stream_lp_alpha: f64,
    /// Filter state, in joint space, carried across ticks.
    stream_filt: [f64; MAX_JOINTS],

    // Shutdown retreat.
    park: ShutdownPark,

    // Bus rescan (BUS_SCAN): the next id to ping, the settle countdown
    // after the last ping, and the epoch the snapshot publishes.
    scan_next: Option<u8>,
    scan_settle: u8,
    /// Countdown reload, from [`SCAN_SETTLE_S`] at this tick rate.
    scan_settle_ticks: u8,
    scan_epoch: u32,
    /// Tick after a bus comes up at which the selfcheck runs, from
    /// [`BOOT_SELFCHECK_S`] at this tick rate.
    boot_selfcheck_tick: u64,
    /// Tick of the one re-scan that follows a boot-time link cycle.
    rescan_at: Option<u64>,
    /// The bring-up after a link cycle has run; the rescan judges it next.
    rescan_configured: bool,

    // Opt-in per-phase tick profiler (see `TickProfile`).
    profile_on: bool,
    profile: TickProfile,

    // Snapshot.
    writer: SnapshotWriter<StateSnapshot>,
    snap: StateSnapshot,
}

impl<B: DriverBus> RtCore<B> {
    /// Build the core, boot-configure the bus (config repeats + scan per
    /// the robot config), and hand back the command-plane handles. All
    /// tick-path storage is allocated here.
    pub fn new(
        bundle: &ConfigBundle,
        mut bus: B,
        hooks: RtHooks,
    ) -> Result<(Self, RtHandles), CoreError> {
        let robot = &bundle.robot;
        if robot.joints.len() != MAX_JOINTS {
            return Err(CoreError::JointCount {
                got: robot.joints.len(),
                expected: MAX_JOINTS,
            });
        }
        let dt = robot.robot.tick_dt_s;
        let tool = bundle.active_tool();
        bus.boot_configure(robot, tool, robot.bus.boot_config_repeats)?;
        let gripper = tool.filter(|g| g.driver.is_some());

        let conv: [JointConversion; MAX_JOINTS] =
            std::array::from_fn(|i| JointConversion::from_config(&robot.joints[i]));
        let torque_cal: [TorqueCal; MAX_JOINTS] = std::array::from_fn(|i| {
            let j = &robot.joints[i];
            TorqueCal {
                gear_ratio: j.gear_ratio,
                gear_efficiency: j.gear_efficiency,
                kt_nm_a: j.kt_nm_a,
                dir: j.dir,
            }
        });
        // Config kt until the boot one-shot resolves the drivers' own
        // (`kt_source = "auto"`), which happens while still BOOTING.
        let torque_ma_factor: [f64; MAX_JOINTS] =
            std::array::from_fn(|i| torque_cal[i].factor(torque_cal[i].kt_nm_a));
        // Per-tick torque budget from each joint's declared slew ceiling.
        // A joint that declares none is unlimited, which is the behaviour
        // every joint had before the limit was enforced.
        let torque_slew = dispatch::TorqueSlew::new(std::array::from_fn(|i| {
            robot.joints[i]
                .limits
                .for_mode(LimitMode::Exec)
                .torque_rate_nm_s
                .map_or(f64::INFINITY, |rate| rate * dt)
        }));
        let (writer, snapshots) = snapshot_channel::<StateSnapshot>();
        let (stream_tx, stream_rx) = snapshot_channel::<StreamSetpoint>();
        let heartbeat = Arc::new(AtomicBool::new(false));
        let stream_sent = Arc::new(AtomicU64::new(0));
        let has_can_gripper = gripper.is_some();
        let homing_gcmd = if has_can_gripper {
            GripperCommand::FirmwarePoll
        } else {
            GripperCommand::NoGripper
        };
        let core = Self {
            dt,
            tick: 0,
            bus,
            bus_state: BusState::new(),
            conv,
            sector_done: [false; MAX_JOINTS],
            bus_booted_at: 0,
            drive_clear_at: Some(BOOT_CLEAR_TICKS),
            drive_faults_from: BOOT_CLEAR_TICKS + u64::from(robot.ticks(CLEAR_SETTLE_S).max(1)) + 1,
            config_repush_armed_at: 0,
            boot: BootConfig {
                robot: robot.clone(),
                tool: tool.cloned(),
                config_repeats: robot.bus.boot_config_repeats,
            },
            torque_ma_factor,
            torque_slew,
            torque_cal,
            kt_auto: robot.robot.kt_source == KtSource::Auto,
            node_of: std::array::from_fn(|i| robot.joints[i].node_id),
            gripper_node: robot.bus.gripper_node,
            has_can_gripper,
            jog_pack: match robot.jog.control_mode {
                ControlMode::Pid => Pack::Pid,
                ControlMode::Pd => Pack::Pd,
            },
            gravity: hooks.gravity,
            payload: (0.0, [0.0; 3], None),
            gravity_scale: robot.gravity_scale,
            jog: hooks.jog,
            stream: hooks.stream,
            stream_shaped: hooks.stream_shaped,
            stream_is_shaped: false,
            stream_commanded: [0.0; MAX_JOINTS],
            stream_carry: ([0.0; MAX_JOINTS], [0.0; MAX_JOINTS], 0),
            exec: ExecPlayback::new(
                hooks.samples,
                hooks.settle,
                dt,
                robot.motion.execution_override_transition_s,
                std::array::from_fn(|i| {
                    robot.joints[i]
                        .limits
                        .for_mode(LimitMode::Exec)
                        .acceleration_rad_s2
                }),
            ),
            estop: EstopMonitor::new(hooks.estop),
            io: hooks.io,
            io_lines: [0; MAX_IO_LINES],
            io_debounce: [Debouncer::new(); MAX_IO_LINES],
            n_io_inputs: robot.io.inputs.len(),
            n_io_outputs: robot.io.outputs.len(),
            io_out_dirty: !robot.io.outputs.is_empty(),
            flash: hooks.flash,
            commands: hooks.commands,
            fk: hooks.fk,
            homing: HomingSystem::new(bundle),
            ref_check_nm: robot.homing.reference_check_nm.clone(),
            ref_check_sum: [0.0; MAX_JOINTS],
            ref_check_n: 0,
            link_recovered: false,
            tool_hold: false,
            tool_hold_logged: false,
            tool_hold_until: 0,
            errors: ErrorManager::new(dt),
            timing: LoopTiming::new(dt, robot.loop_timing()),
            bus_faults: BusFaultLogs::new(u64::from(robot.ticks(BUS_FAULT_LOG_PERIOD_S).max(1))),
            bus_tx_failures: 0,
            rt_fifo: false,
            rt_pinned: false,
            self_heal_armed: [true; crate::NUM_NODES],
            bus_rx_failures: 0,
            config_resend_failures: 0,
            settle_residual_rad: 0.0,
            config_resend_pending: 0,
            config_resend_retry_at: 0,
            config_resend_ticks: robot
                .bus
                .config_resend_offsets_s
                .iter()
                .map(|s| u64::from(robot.ticks(*s)))
                .collect(),
            bus_off_events_seen: 0,
            tx_fail_streak: 0,
            gripper_tx_fail_streak: 0,
            tx_fault_latch_ticks: robot.ticks(robot.bus.lost_s).max(1),
            ranges_confirm_ticks: robot.ticks(RANGES_CONFIRM_S).max(1),
            mode: Mode::Booting,
            state: ArmState::Disabled,
            enable_seq: 0,
            homed: false,
            sound: robot
                .sound
                .map(|s| (robot.joints[s.joint].node_id, s.loudness_ma)),
            cued: None,
            ranges: DriveRanges::new(robot),
            ranges_due: None,
            soft_estop: false,
            hw_estop: false,
            estop_standing: false,
            park_asserted: false,
            gravity_comp: true,
            not_homed_refused: false,
            q: [0.0; MAX_JOINTS],
            qd: [0.0; MAX_JOINTS],
            tau: [0.0; MAX_JOINTS],
            q_filt: [0.0; MAX_JOINTS],
            qd_filt: [0.0; MAX_JOINTS],
            tau_filt: [0.0; MAX_JOINTS],
            tau_ext: [0.0; MAX_JOINTS],
            tau_static: [0.0; MAX_JOINTS],
            filters_seeded: false,
            observer: MomentumObserver::new(robot),
            collision: CollisionMonitor::new(robot),
            ring: RingGuard::new(LOOP_RING),
            hold_cycle: RingGuard::new(HOLD_CYCLE),
            calmed: [false; MAX_JOINTS],
            momentum: [0.0; MAX_JOINTS],
            coriolis: [0.0; MAX_JOINTS],
            g: [0.0; MAX_JOINTS],
            setpoints: [JointSetpoint::zero_velocity(); MAX_JOINTS],
            cmds: [JointCommand::idle(); MAX_JOINTS],
            mirror: CommandMirror::default(),
            q_target: [0.0; MAX_JOINTS],
            qd_target: [0.0; MAX_JOINTS],
            scratch_q: [0.0; MAX_JOINTS],
            scratch_qd: [0.0; MAX_JOINTS],
            scratch_tau: [0.0; MAX_JOINTS],
            gripper_gate: GripperGate::default(),
            gripper_settle: GripperSettle::new(
                dt,
                &gripper
                    .and_then(|g| g.driver.as_ref())
                    .map(|d| d.settle)
                    .unwrap_or_default(),
            ),
            calibrate_pending: false,
            homing_gcmd,
            jog_active: false,
            jog_released: false,
            stream_released: false,
            release_rest_ref: None,
            release_rest_streak: 0,
            release_rest_generation: [0; MAX_JOINTS],
            release_rest_needed: robot.ticks(RELEASE_REST_WINDOW_S).max(1),
            jog_joints: 0,
            jog_blocked: 0,
            heartbeat: heartbeat.clone(),
            hb_silence: 0,
            hb_timeout_ticks: robot.ticks(EXEC_HEARTBEAT_TIMEOUT_S).max(1),
            stream_rx,
            stream_scale: (1.0, 1.0),
            jog_accel_scale: 1.0,
            stream_sent: stream_sent.clone(),
            stream_last_rx_tick: 0,
            // The watchdog is READ in phase 7 and FED in phase 8 (the
            // setpoint intake), so even a stream that lands a fresh
            // target on every single tick always shows one tick of age
            // at the check. A one-tick window is therefore unsatisfiable
            // — it latches RTI_LINK_LOST on the second tick of every
            // stream, however fast the client is — and two ticks is the
            // smallest window a live stream can meet. Tick rates where
            // `round(command_timeout_s / dt) >= 2` keep the configured
            // window exactly; only rates whose tick period approaches
            // the window itself are raised.
            stream_timeout_ticks: robot.ticks(robot.stream.command_timeout_s).max(2),
            stream_window_ticks: robot.ticks(robot.stream.success_window_s).max(1),
            stream_window_pos: 0,
            stream_window_applied: 0,
            stream_sent_base: 0,
            stream_success: 0.0,
            stream_discard: 0.0,
            stream_lp_alpha: lowpass_alpha(robot.stream.lowpass_cutoff_hz, dt),
            stream_filt: [0.0; MAX_JOINTS],
            park: ShutdownPark::from_config(robot),
            scan_next: None,
            scan_settle: 0,
            scan_settle_ticks: u8::try_from(robot.ticks(SCAN_SETTLE_S).max(1)).unwrap_or(u8::MAX),
            scan_epoch: 0,
            boot_selfcheck_tick: u64::from(robot.ticks(BOOT_SELFCHECK_S).max(1)),
            rescan_at: None,
            rescan_configured: false,
            profile_on: false,
            profile: TickProfile::default(),
            writer,
            snap: StateSnapshot::default(),
        };
        Ok((
            core,
            RtHandles {
                snapshots,
                heartbeat: ExecHeartbeat { flag: heartbeat },
                stream: StreamInput {
                    writer: stream_tx,
                    sent: stream_sent,
                },
            },
        ))
    }

    /// Current operating mode.
    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// Tick period \[s\] from the robot config.
    pub fn tick_dt_s(&self) -> f64 {
        self.dt
    }

    /// Whether the home references are valid.
    pub fn homed(&self) -> bool {
        self.homed
    }

    /// The bus backend (sim scenario hooks, backend switching in `par6d`).
    pub fn bus_mut(&mut self) -> &mut B {
        &mut self.bus
    }

    /// Adopt a newly fitted tool's gripper — the `select_tool`
    /// follow-through for the jaw.
    ///
    /// The homing system takes the new pinion radius and homing plan and
    /// drops the reference latched against the jaw that came off. A driven
    /// tool also has its own current, velocity and voltage limits, which
    /// have to reach the node before anything drives it: the limits stored
    /// for that node are replaced too, so every later resend (reconnect,
    /// FLASHING exit) carries them as well.
    pub fn set_gripper_tool(
        &mut self,
        gripper: Option<&par6_config::ToolConfig>,
        gripper_node: par6_bus::NodeId,
        repeats: u8,
    ) {
        let dt = self.dt;
        self.boot.tool = gripper.cloned();
        self.bus.fit_tool(&self.boot.robot, gripper);
        // What the gripper node last said is the old tool's drive talking:
        // its readings and faults are not the new tool's, or anyone's.
        self.bus_state.nodes[usize::from(gripper_node)] = par6_bus::NodeState::default();
        self.bus_state.gripper = par6_bus::GripperState::default();
        self.homing.set_gripper(&self.boot.robot, gripper, dt);
        let driver = gripper.and_then(|g| g.driver.as_ref());
        // Whether there is a gripper node to keep fresh, drive and settle
        // is the tool's, not the boot's.
        self.has_can_gripper = driver.is_some();
        self.homing_gcmd = if self.has_can_gripper {
            GripperCommand::FirmwarePoll
        } else {
            GripperCommand::NoGripper
        };
        self.gripper_settle = GripperSettle::new(dt, &driver.map(|d| d.settle).unwrap_or_default());
        self.gripper_gate = GripperGate::default();
        if let Some(d) = driver {
            let tune = par6_bus::DriveTune {
                gains: d.gains,
                ilim_ma: d.ilim_ma,
                velocity_limit_ticks_s: d.velocity_limit_ticks_s,
                voltage_limit_mv: d.voltage_limit_mv,
            };
            if let Err(e) = self.bus.retune_node(gripper_node, &tune, repeats) {
                log::error!("select_tool: the gripper node refused its new limits: {e}");
            }
        }
    }

    /// Send joint `i`'s drive its configured tune, its velocity loop's
    /// gains scaled by `share`.
    fn retune_joint(&mut self, i: usize, share: f64) {
        let joint = &self.boot.robot.joints[i];
        let mut gains = joint.gains;
        gains.kpv *= share;
        gains.kiv *= share;
        let tune = par6_bus::DriveTune {
            gains,
            ilim_ma: joint.ilim_ma,
            velocity_limit_ticks_s: joint.velocity_limit_ticks_s,
            voltage_limit_mv: joint.voltage_limit_mv,
        };
        if let Err(e) = self.bus.retune_node(self.node_of[i], &tune, 1) {
            log::error!("J{}: the drive refused its gains: {e}", i + 1);
        }
    }

    /// Whether the arm has stopped travelling: every joint inside
    /// [`RELEASE_REST_BAND_RAD`] of where it was for
    /// [`RELEASE_REST_WINDOW_S`].
    fn at_measured_rest(&self) -> bool {
        self.release_rest_streak >= self.release_rest_needed
    }

    /// Measured joint positions \[rad\] — what a backend swap seeds the
    /// incoming simulator from, so the toggle does not move the model.
    pub fn measured_q(&self) -> [f64; MAX_JOINTS] {
        self.q
    }

    /// Swap the bus backend under a running core.
    ///
    /// The arm this core is talking to becomes a DIFFERENT arm, so
    /// everything derived from the old one is dropped rather than
    /// carried across: per-node freshness, the encoder sector each
    /// joint's conversion was boot-calibrated to, the measurement
    /// filters, and the home reference. The boot one-shots re-run from
    /// this tick, so the new backend gets the same selfcheck, kt fetch
    /// and config re-sends it would have got at startup.
    ///
    /// Motion is NOT stopped here — the command plane cancels the queue
    /// and the active stream before it calls this, because a swap that
    /// left a move running would resume it against an arm whose position
    /// is not yet known. What is left running is the mode: an ENABLED
    /// core comes out of this in BOOTING, which every motion mode is
    /// unreachable from, and reaches IDLE again when the selfcheck says
    /// the new bus answered.
    ///
    /// A backend that cannot be opened never reaches this — callers
    /// build it first, so the failure has a reply channel — and one that
    /// cannot be `boot_configure`d is refused here with the OLD bus
    /// still installed and still driving the arm.
    pub fn replace_bus(&mut self, mut bus: B) -> Result<(), CoreError> {
        bus.start_at(self.tick);
        bus.boot_configure(
            &self.boot.robot,
            self.boot.tool.as_ref(),
            self.boot.config_repeats,
        )?;
        self.bus = bus;
        self.boot_on_new_bus();
        Ok(())
    }

    /// Put the simulator `sim` in front of the arm without letting go of
    /// the arm.
    ///
    /// The core comes out as it does from [`Self::replace_bus`], reading
    /// and commanding `sim` alone. The arm's bus is not closed: it goes to
    /// `hand_off` with the frames that hold the arm where it stands — a
    /// joint resting on a position target keeps that frame, a moving one
    /// is stopped the way an e-stop stops it — for the caller to
    /// [`keep`](HeldArm::keep), and [`Self::resume`] takes it back.
    ///
    /// The arm is handed off before `sim` is brought up: it gets no frames
    /// until someone keeps it, and a simulator builds its plant in
    /// `boot_configure`. So an `Err` leaves the arm with the caller and a
    /// simulator that never came up installed; the caller resumes.
    pub fn stand_in(&mut self, sim: B, hand_off: impl FnOnce(HeldArm<B>)) -> Result<(), CoreError> {
        if self.mode == Mode::Flashing {
            return Err(CoreError::Flashing);
        }
        if self.mode == Mode::Homing {
            // The seek's reduced current limits come off the drives
            // before nothing is left to restore them.
            self.leave_mode(Mode::Idle);
        }
        let (hold, target) = self.hold_frames();
        let held = HeldArm {
            bus: std::mem::replace(&mut self.bus, sim),
            tick: self.tick,
            state: std::mem::replace(&mut self.bus_state, BusState::new()),
            hold,
            // The empty poll feeds the jaw drive's watchdog and leaves
            // the grip it holds alone.
            gripper: if self.has_can_gripper {
                GripperCommand::FirmwarePoll
            } else {
                GripperCommand::NoGripper
            },
            target,
            limp: self.mode == Mode::SafetyStop,
            conv: self.conv,
            sector_done: self.sector_done,
            ranges: self.ranges,
            ranges_due: self.ranges_due.take(),
            homed: self.homed,
            arm_state: self.state,
            gripper_gate: self.gripper_gate,
            bus_booted_at: self.bus_booted_at,
            config_repush_armed_at: self.config_repush_armed_at,
            node_of: self.node_of,
            bus_faults: FaultLog::new(self.bus_faults.rx.period_ticks),
            drive_fault_logged: false,
            lost: None,
        };
        hand_off(held);
        self.bus.start_at(self.tick);
        let configured = self.bus.boot_configure(
            &self.boot.robot,
            self.boot.tool.as_ref(),
            self.boot.config_repeats,
        );
        self.boot_on_new_bus();
        Ok(configured?)
    }

    /// Take the arm back from the simulator standing in for it, as it
    /// was left: its bus never closed, so its drives kept their counts
    /// and its references stand, and it rests where it was held. An arm
    /// that lost a drive meanwhile comes back unreferenced, with the
    /// error that says why.
    ///
    /// Returns the simulator, for the caller to drop once the arm is
    /// getting frames again: freeing a plant is not quick.
    pub fn resume(&mut self, held: HeldArm<B>) -> B {
        // Whatever the simulator was doing ends on the simulator.
        self.leave_mode(Mode::Idle);
        let stood_in = std::mem::replace(&mut self.bus, held.bus);
        self.bus.start_at(self.tick);
        self.bus_state = held.state;
        self.bus_off_events_seen = self.bus.link_health().bus_off_events;
        self.conv = held.conv;
        self.sector_done = held.sector_done;
        self.ranges = held.ranges;
        self.ranges_due = held.ranges_due;
        self.homed = held.homed;
        self.not_homed_refused = false;
        if let Some((joint, code)) = held.lost {
            self.errors.latch(code, Some(joint));
        }
        self.gripper_gate = held.gripper_gate;
        self.gripper_settle.disarm();
        // Nothing owed to the simulator's drives reaches the arm's.
        self.bus_booted_at = held.bus_booted_at;
        self.config_repush_armed_at = held.config_repush_armed_at;
        self.config_resend_pending = 0;
        self.drive_clear_at = None;
        self.drive_faults_from = self.tick;
        self.tool_hold = false;
        self.rescan_at = None;
        self.filters_seeded = false;
        let mut at = held.target;
        for (i, at) in at.iter_mut().enumerate() {
            let node = &self.bus_state.nodes[usize::from(self.node_of[i])];
            if let Some(pos) = node.position_ticks {
                self.q[i] = self.conv[i].joint_rad(pos);
            }
            if at.is_nan() || (*at - self.q[i]).abs() > HELD_TARGET_BAND_RAD {
                *at = self.q[i];
            }
        }
        self.reseed_motion_targets();
        self.refresh_gravity();
        let applied = if self.gravity_applied() && !held.limp {
            self.g
        } else {
            [0.0; MAX_JOINTS]
        };
        self.torque_slew.seed(&applied);
        self.state = held.arm_state;
        if held.limp {
            self.mode = Mode::SafetyStop;
        } else {
            self.mode = Mode::Idle;
            self.rest_into_hold(at);
        }
        stood_in
    }

    /// The frames that keep the arm where it stands with nothing computing
    /// for it, and the pose they hold it at. A joint resting on a position
    /// target keeps its frame, so its drive sees no change at all; a limp
    /// arm stays limp; any other joint gets the e-stop's zero-velocity
    /// hold, since a frozen gravity torque alone follows nothing.
    fn hold_frames(&self) -> ([JointCommand; MAX_JOINTS], [f64; MAX_JOINTS]) {
        let mut target = [f64::NAN; MAX_JOINTS];
        if self.mode == Mode::SafetyStop {
            return (self.cmds, target);
        }
        let mut setpoints = self.setpoints;
        dispatch::law_active_error(self.gravity_applied(), &self.g, &mut setpoints);
        let mut hold = self.cmds;
        let mut slew = self.torque_slew;
        dispatch::commit(
            &setpoints,
            &self.conv,
            &self.torque_ma_factor,
            &mut slew,
            false,
            &mut hold,
            &mut CommandMirror::default(),
        );
        // HOMING sends its own frames: `cmds` is from before the seek.
        if self.mode != Mode::Homing {
            for i in 0..MAX_JOINTS {
                let sent = self.cmds[i];
                if sent.pos.is_some() && sent.vel == Some(0) {
                    hold[i] = sent;
                    target[i] = self.mirror.q[i];
                }
            }
        }
        (hold, target)
    }

    /// The bring-up every newly installed bus gets: nothing learned from
    /// the last one is carried over, and the boot one-shots run again.
    fn boot_on_new_bus(&mut self) {
        self.bus_state = BusState::new();
        // Bus-off events counted on the old bus are no fault of the new one.
        self.bus_off_events_seen = self.bus.link_health().bus_off_events;
        self.sector_done = [false; MAX_JOINTS];
        self.filters_seeded = false;
        self.bus_booted_at = self.tick;
        self.arm_drive_clear();
        self.config_repush_armed_at = self.tick;
        self.link_recovered = false;
        self.tool_hold = false;
        self.rescan_at = None;
        self.rescan_configured = false;
        self.homed = false;
        self.not_homed_refused = false;
        self.mode = Mode::Booting;
        self.state = ArmState::Disabled;
    }

    /// Simulator/teleport path: declare the home references valid (or
    /// invalidate them) without running the homing sequence. `par6d`
    /// exposes this only in simulator mode (`SYS_NOT_SIMULATOR` gate) —
    /// on hardware, `homed` is owned by the homing FSM.
    pub fn set_homed(&mut self, homed: bool) {
        self.homed = homed;
        if homed {
            self.not_homed_refused = false;
        }
    }

    /// Simulator/teleport path: re-base joint `joint`'s wire conversion
    /// so encoder reading `motor_ticks` maps to `joint_rad`, and seed the
    /// measured mirrors at that value. Stale wire readings from before
    /// the re-reference are dropped so they are never re-interpreted
    /// under the new mapping. `par6d` calls this after re-seeding the sim
    /// plant; on hardware, references are owned by the homing FSM.
    pub fn set_joint_reference(&mut self, joint: usize, motor_ticks: i32, joint_rad: f64) {
        if joint >= MAX_JOINTS {
            return;
        }
        self.conv[joint].set_home(motor_ticks, joint_rad);
        self.ranges.arm(
            &mut self.bus,
            &mut self.bus_state.nodes,
            joint,
            &self.conv[joint],
        );
        self.sector_done[joint] = true;
        let node = &mut self.bus_state.nodes[usize::from(self.node_of[joint])];
        node.position_ticks = None;
        node.speed_ticks_s = None;
        self.q[joint] = joint_rad;
        self.qd[joint] = 0.0;
        self.q_filt[joint] = joint_rad;
        self.qd_filt[joint] = 0.0;
    }

    /// Adopt `q` \[rad\] as the pose the plant was just re-seeded to.
    ///
    /// The core half of a teleport, after the bus has moved: a re-seeded
    /// plant reports the WRAPPED boot reading first, so each joint's
    /// conversion is re-based to make that reading map exactly to the
    /// teleported angle. Then the arm counts as homed and every motion
    /// target is reseeded off the new pose, or the next tick would drive
    /// toward wherever the arm used to be.
    ///
    /// The bus half stays at the call site, which already holds the
    /// concrete bus type.
    pub fn adopt_landed_pose(&mut self, robot: &par6_config::RobotConfig, q: &[f64; MAX_JOINTS]) {
        for (i, joint) in robot.joints.iter().enumerate() {
            let conv = par6_bus::spectral::JointConversion::from_config(joint);
            let true0 = conv.motor_ticks(q[i]);
            let wrapped0 = true0.rem_euclid(1i32 << joint.encoder_bits);
            self.set_joint_reference(i, wrapped0, q[i]);
        }
        self.set_homed(true);
        self.reseed_motion_targets();
        // The landed pose's own feedforward from its first tick. Ramped
        // from the pose the arm left, the drives carry the difference on
        // their loops meanwhile, and the landing creeps as those unwind.
        self.refresh_gravity();
        let applied = if self.gravity_applied() {
            self.g
        } else {
            [0.0; MAX_JOINTS]
        };
        self.torque_slew.seed(&applied);
    }

    /// The collision observer's tick. It needs referenced angles for the
    /// model to describe the arm; without them, or without dynamics,
    /// `tau_ext` is the static estimate.
    fn observe(&mut self, period_s: f64) {
        let wanted = self.collision.mode() != CollisionMode::Off
            && self.homed
            && self.gravity.describes_arm();
        if wanted
            && self.gravity.momentum(
                &self.q,
                &self.qd_filt,
                &mut self.momentum,
                &mut self.coriolis,
            )
        {
            self.observer.step(
                &self.momentum,
                &self.coriolis,
                &self.g,
                &self.tau,
                &self.qd_filt,
                period_s,
            );
        } else {
            self.observer.reset();
        }
        if !self.observer.estimate(&mut self.tau_ext) {
            self.tau_ext = self.tau_static;
        }
    }

    /// The gravity feedforward at the current `q`, scaled per joint.
    fn refresh_gravity(&mut self) {
        self.gravity.gravity(&self.q, &mut self.g);
        for (g, scale) in self.g.iter_mut().zip(self.gravity_scale) {
            *g *= scale;
        }
    }

    /// Simulator/teleport path: re-aim every motion hold at the landed
    /// pose, after the [`set_joint_reference`](Self::set_joint_reference)
    /// calls have moved `q`. The mode laws hold position by re-sending
    /// their last target every tick — EXEC's starved-ring hold, STREAM's
    /// tracker state, JOG's integrated target — and the wire speed
    /// channel is only a feedforward, so a hold left aimed at the
    /// pre-teleport pose would actively drag the arm back to it.
    pub fn reseed_motion_targets(&mut self) {
        // Whatever is waiting in the streaming slot was computed for the
        // pose the arm has just stopped being in. The slot is
        // latest-wins, so leaving it would apply that stale target on the
        // very next tick — and a shaped setpoint is commanded through a
        // clamp, which moves the arm the whole way there in one tick.
        let _ = self.stream_rx.take();
        let q = self.q;
        self.exec.reseed_hold(&q);
        self.stream.activate(&q);
        self.stream_shaped.activate(&q);
        self.stream_carry.2 = 0;
        self.stream_commanded = q;
        self.jog.activate(&q);
        self.q_target = q;
    }

    /// Replace the EXEC completion policy (takes effect at the next
    /// command boundary) — the `set_completion_policy` follow-through
    /// from the command plane.
    pub fn set_settle_policy(&mut self, policy: Box<dyn SettlePolicy>) {
        self.exec.set_policy(policy);
    }

    /// Swap the gravity model — the `select_tool` follow-through.
    ///
    /// A different tool is a different load on every gravity-loaded joint,
    /// so the feedforward has to come from a model built for it. Applied
    /// off-tick through a `CoreOp`, like every other core mutation.
    pub fn set_gravity(&mut self, mut gravity: Box<dyn GravityModel>) {
        // The declared payload is the RT's to keep: a model built elsewhere
        // may predate the latest one.
        let (mass, com, inertia) = self.payload;
        gravity.set_payload(mass, com, inertia);
        self.gravity = gravity;
        self.observer.reset();
    }

    /// Swap the forward-kinematics model — the `select_tool`
    /// follow-through for everything that reads a TCP pose.
    pub fn set_fk(&mut self, fk: Box<dyn ForwardKin>) {
        self.fk = fk;
    }

    /// The home offset the next homing of `joint` latches against, for a
    /// newly fitted tool. The reference already latched stands: the
    /// encoder reads the same joint angle whatever is bolted on, and the
    /// tool only moves where a stop that homes against its body sits.
    pub fn set_tool_home_offset(&mut self, joint: usize, offset_rad: f64) {
        if joint < MAX_JOINTS {
            self.homing.set_home_offset(joint, offset_rad);
        }
    }

    /// Reset the loop timing statistics (the `reset_loop_stats`
    /// follow-through); the warmup gate re-arms. The scheduling flags are
    /// state, not statistics, and survive.
    pub fn reset_loop_stats(&mut self) {
        self.timing.reset();
    }

    /// Record whether the run loop's scheduling setup took effect.
    pub fn record_rt_sched(&mut self, fifo: bool, pinned: bool) {
        self.rt_fifo = fifo;
        self.rt_pinned = pinned;
    }

    /// Shutdown phase 1: force the standing halt. Any working mode drops
    /// to IDLE, whose law commands active zero velocity (or the gravity
    /// float), so subsequent ticks bring the arm to a commanded stop
    /// before the process exits. BOOTING / ACTIVE_ERROR / SAFETY_STOP
    /// already run a stationary law and are left in place; FLASHING is a
    /// bus-silent maintenance window and must stay silent.
    pub(crate) fn shutdown_halt(&mut self) {
        if matches!(
            self.mode,
            Mode::Idle | Mode::Booting | Mode::ActiveError | Mode::SafetyStop | Mode::Flashing
        ) {
            return;
        }
        let _ = self.request_mode(Mode::Idle);
    }

    /// Ticks the shutdown retreat may run before its timeout.
    pub(crate) fn shutdown_park_timeout_ticks(&self) -> u32 {
        self.park.timeout_ticks
    }

    /// Shutdown phase 0: start the configured retreat to the rest pose.
    /// Returns whether a retreat is running; `false` means the exit goes
    /// straight to the halt.
    ///
    /// Only a homed, enabled, error-free arm retreats — the retreat is a
    /// motion to an absolute pose, so it needs exactly the reference and
    /// the enable a planned move needs, and an arm in ACTIVE_ERROR must
    /// not be driven anywhere. The order is the reBot exit: the jaws are
    /// held first (a stop, not a release — a grasped part stays grasped,
    /// and a stop on a calibrated gripper re-targets the reported jaw
    /// byte so the firmware holds where it is), then the arm goes under
    /// position control with G(q) feed-forward through STREAM, with the
    /// velocity ceilings scaled so no joint exceeds the configured
    /// retreat speed; acceleration and jerk keep their STREAM ceilings,
    /// which is what makes a slow retreat smooth rather than sluggish.
    /// The scale is restored by [`RtCore::shutdown_park_end`] whatever
    /// happens.
    pub(crate) fn shutdown_park_begin(&mut self) -> bool {
        if !self.park.enabled || self.mode == Mode::Flashing {
            return false;
        }
        if !self.homed || self.state != ArmState::Enabled || self.errors.any_hard() {
            log::info!(
                "shutdown: no retreat (homed={}, state={:?}, hard errors={})",
                self.homed,
                self.state,
                self.errors.any_hard()
            );
            return false;
        }
        if self.has_can_gripper {
            self.apply_command(RtCommand::GripperStop);
        }
        // A working mode can only leave for IDLE, and the exit arrives in
        // whatever mode the last command left behind — EXEC after a
        // finished move, JOG after a jog. Idling first abandons that work,
        // which is what a shutdown means anyway.
        if let Err(refusal) = self
            .request_mode(Mode::Idle)
            .and_then(|()| self.request_mode(Mode::Stream))
        {
            log::warn!("shutdown: retreat refused ({refusal:?}); halting in place");
            return false;
        }
        self.park.saved_scale = self.stream_scale;
        let f = self.park.speed_fractions;
        self.stream.set_scale_per_joint(&f, 1.0);
        self.stream_scale = (f.iter().copied().fold(1.0, f64::min), 1.0);
        let (min, max) = self.park.hard_bounds;
        self.stream.set_bounds(&min, &max);
        log::info!(
            "shutdown: retreating to the rest pose at {:?} of the STREAM velocity limits",
            f.map(|v| (v * 1000.0).round() / 1000.0)
        );
        self.park.running = true;
        true
    }

    /// One retreat step, called before each tick while the retreat runs:
    /// re-targets the rest pose and feeds the stream watchdog. Returns
    /// `true` once every joint measures within tolerance of the pose,
    /// or when the retreat can no longer run (a hard error dropped the
    /// mode) — the caller then proceeds to the halt.
    pub(crate) fn shutdown_park_feed(&mut self) -> bool {
        if !self.park.running || self.mode != Mode::Stream {
            return true;
        }
        let farthest = self
            .q
            .iter()
            .zip(&self.park.target)
            .map(|(q, t)| (q - t).abs())
            .fold(0.0, f64::max);
        if farthest < self.park.tolerance_rad {
            log::info!("shutdown: rest pose reached (farthest joint {farthest:.4} rad)");
            return true;
        }
        self.q_target = self.park.target;
        self.stream.set_target(&self.park.target);
        self.stream_last_rx_tick = self.tick;
        false
    }

    /// End the retreat: restore the stream scale the retreat overrode.
    /// Runs on every exit from the retreat, reached or not.
    pub(crate) fn shutdown_park_end(&mut self) {
        if !self.park.running {
            return;
        }
        self.park.running = false;
        let (v, a) = self.park.saved_scale;
        self.stream.set_scale(v, a);
        self.stream_scale = (v, a);
        let (min, max) = self.park.soft_bounds;
        self.stream.set_bounds(&min, &max);
    }

    /// Whether every joint's measured speed is inside the shutdown rest
    /// band — the condition the exit path waits on before idling the
    /// drives.
    pub(crate) fn at_rest(&self) -> bool {
        self.qd_filt.iter().all(|v| v.abs() < SHUTDOWN_REST_RAD_S)
    }

    /// Shutdown phase 2: terminal limp. SAFETY_STOP's law is torque-only
    /// 0 N·m, so the tick after this call puts a frame on the bus that
    /// idles the drives on purpose — instead of leaving them to act on
    /// the last motion frame until the CAN watchdog expires and drops
    /// them out mid-hold. No-op in FLASHING (the bus is silent by
    /// contract there, and the arm is parked and asserted).
    pub(crate) fn shutdown_limp(&mut self) {
        if self.mode == Mode::Flashing {
            return;
        }
        let _ = self.request_mode(Mode::SafetyStop);
    }

    /// One tick of the core. `period_s` is the measured loop period (the
    /// virtual-tick tests feed the nominal `dt`); `overrun` marks a
    /// missed deadline as measured by the caller.
    pub fn tick(&mut self, period_s: f64, overrun: bool) {
        self.tick += 1;
        self.bus.begin_tick(self.tick);
        // The profiler's clock reads are the only cost of the opt-in: one
        // vDSO `clock_gettime` per phase, none at all while it is off.
        let mut laps = [0u32; TICK_PHASES];
        let mut mark = if self.profile_on {
            Some(Instant::now())
        } else {
            None
        };

        // Phase 2: GPIO read + debounce — the e-stop (reaction in phase
        // 7) and the box's own inputs, which mean nothing to the runtime
        // and are published verbatim.
        self.hw_estop = self.estop.pressed();
        self.read_io_inputs();
        lap(&mut mark, &mut laps, 0);

        // Phase 3: loop-period statistics and degradation bands.
        let health = self.timing.record(period_s, overrun);
        lap(&mut mark, &mut laps, 1);

        // Phase 4: boot one-shots.
        self.boot_oneshots();
        lap(&mut mark, &mut laps, 2);

        // Phase 5: at most one external command.
        if let Some(cmd) = self.commands.poll() {
            self.apply_command(cmd);
        }
        self.exec.clock_tick();

        // Phase 5b: a level this tick's command changed reaches the pins
        // in the same tick, so a client that writes and then reads the
        // next STATUS sees what it asked for.
        self.drive_io_outputs();
        lap(&mut mark, &mut laps, 3);

        // Phase 6: RX drain → state pipeline (measure-then-command).
        self.drain_and_derive();
        lap(&mut mark, &mut laps, 4);

        // Gravity: computed every tick, published always.
        self.refresh_gravity();

        // External torque: what the measured torque carries beyond the
        // model — a contact, a payload the model does not know, a hand on
        // the arm.
        for i in 0..MAX_JOINTS {
            self.tau_static[i] = self.tau_filt[i] - self.g[i];
        }
        self.observe(period_s);
        lap(&mut mark, &mut laps, 5);

        // Phase 7: error checks and reactions.
        self.check_errors(health);
        lap(&mut mark, &mut laps, 6);

        // Phase 8: mode dispatch → TX → poll slot.
        self.dispatch_and_send();
        lap(&mut mark, &mut laps, 7);

        // Phase 9: clear-sequence settle countdown.
        if self.errors.tick() {
            for i in 0..MAX_JOINTS {
                if std::mem::take(&mut self.calmed[i]) {
                    self.retune_joint(i, 1.0);
                }
            }
        }
        lap(&mut mark, &mut laps, 8);

        // Phases 2-9 are folded in before the publish so the snapshot
        // that leaves this tick carries this tick's trace; the publish
        // lap itself lands in the NEXT snapshot, one tick late by
        // construction.
        if self.profile_on {
            for (m, l) in self.profile.phase_max_ns.iter_mut().zip(laps) {
                *m = (*m).max(l);
            }
            if overrun {
                self.profile.overrun_ns = laps;
                self.profile.overruns_traced = self.profile.overruns_traced.wrapping_add(1);
            }
        }

        // Phase 10: snapshot publish.
        self.publish();
        lap(&mut mark, &mut laps, 9);
        if self.profile_on {
            let last = TICK_PHASES - 1;
            self.profile.phase_max_ns[last] = self.profile.phase_max_ns[last].max(laps[last]);
            if overrun {
                self.profile.overrun_ns[last] = laps[last];
            }
        }
    }

    /// Switch the per-phase tick profiler on or off; switching it on
    /// starts from a clean profile.
    pub fn set_tick_profile(&mut self, on: bool) {
        self.profile_on = on;
        self.profile = TickProfile::default();
    }

    // ------------------------------------------------------------ boot

    /// The post-homing reference plausibility check: with every joint
    /// held on its drive's own loops at the ready pose, the current it
    /// draws is the load the latched reference implies. A mean residual
    /// against G(q) beyond the configured bound means the reference is
    /// wrong by far more than the model is — a seek that stopped early.
    fn check_reference(&mut self) -> bool {
        if self.ref_check_nm.is_empty() || self.ref_check_n == 0 || !self.gravity.describes_arm() {
            return false;
        }
        let n = f64::from(self.ref_check_n);
        let residuals: [f64; MAX_JOINTS] = std::array::from_fn(|j| self.ref_check_sum[j] / n);
        log::info!(
            "homing reference check: mean holding residual {residuals:.2?} Nm over {n} ticks, \
             bounds {:.2?} Nm",
            self.ref_check_nm
        );
        let mut refused = false;
        for (j, (residual, bound)) in residuals.iter().zip(&self.ref_check_nm).enumerate() {
            if residual.abs() > *bound {
                log::warn!(
                    "homing reference check: J{j} holding residual {residual:+.2} Nm exceeds \
                     {bound:.2} Nm at the ready pose; the reference is refused"
                );
                self.homing.fail_reference(j);
                refused = true;
            }
        }
        refused
    }

    /// The tool the gripper drive reports, when it is not the one fitted:
    /// only a real drive, provisioned with an id, can say. The simulator's
    /// is whatever the bundle fits.
    fn unfitted_drive_tool(&self) -> Option<u8> {
        if self.bus.simulated() {
            return None;
        }
        let reported = self.bus_state.nodes[usize::from(self.gripper_node)]
            .identity
            .map(|d| d.tool_id)
            .filter(|id| *id != 0)?;
        let fitted = self.boot.tool.as_ref().and_then(|t| t.can_tool_id);
        (fitted != Some(reported)).then_some(reported)
    }

    fn gripper_present(&self) -> bool {
        self.bus.connected_nodes() & (1 << u16::from(self.gripper_node)) != 0
    }

    /// Leave BOOTING once the drive and the fitted tool agree, as the
    /// daemon's boot probe has them before anything moves.
    fn release_tool_hold(&mut self) {
        if self.mode != Mode::Booting {
            self.tool_hold = false;
            return;
        }
        let unheard = !self.bus.simulated()
            && self.gripper_present()
            && self.bus_state.nodes[usize::from(self.gripper_node)]
                .identity
                .is_none();
        if unheard && self.tick < self.tool_hold_until {
            return;
        }
        match self.unfitted_drive_tool() {
            Some(id) if !self.tool_hold_logged => {
                self.tool_hold_logged = true;
                log::warn!(
                    "the gripper drive reports tool id {id}, which is not the fitted tool; \
                     holding in BOOTING until it is"
                );
            }
            Some(_) => {}
            None => {
                self.tool_hold = false;
                let _ = self.request_mode(Mode::Idle);
            }
        }
    }

    fn boot_oneshots(&mut self) {
        if self.drive_clear_at == Some(self.tick) {
            self.drive_clear_at = None;
            self.clear_every_drive();
        }
        // Ticks since this BUS came up, not since the process did: a
        // backend swapped in at tick 90 000 needs the same selfcheck and
        // the same config re-sends a backend opened at boot got.
        let since_boot = self.tick - self.bus_booted_at;
        let rescan = self.rescan_at == Some(self.tick);
        if rescan && !self.rescan_configured {
            // The boot probes ran against a deaf bus — every node read as
            // legacy, no kt answered — so the recovered link gets the whole
            // bring-up again. Blocking, as the boot's own was, while nothing
            // on the bus is being driven. Judged on the next tick, once the
            // drain has published what it learned.
            if let Err(e) = self.bus.boot_configure(
                &self.boot.robot,
                self.boot.tool.as_ref(),
                self.boot.config_repeats,
            ) {
                log::error!("the bus bring-up after the link cycle failed: {e}");
            }
            self.arm_drive_clear();
            self.rescan_configured = true;
            self.rescan_at = Some(self.tick + 1);
            return;
        }
        if since_boot == self.boot_selfcheck_tick || rescan {
            self.rescan_at = None;
            let connected = self.bus.connected_nodes();
            let arm_mask: u16 = self
                .node_of
                .iter()
                .fold(0, |m, node| m | (1 << u16::from(*node)));
            if connected & arm_mask == 0 && !self.link_recovered && self.bus.recover_link() {
                // Whole-bus silence, cycled once: the stored-config shots
                // re-arm from this tick and the scan is judged again once
                // the link and the drives have had time to answer.
                self.link_recovered = true;
                self.config_repush_armed_at = self.tick;
                let settle = u64::from(self.boot.robot.ticks(LINK_RECOVERY_SETTLE_S).max(1));
                self.rescan_at = Some(self.tick + settle);
                return;
            }
            for i in 0..MAX_JOINTS {
                if connected & (1 << u16::from(self.node_of[i])) == 0 {
                    self.errors.latch(ErrorCode::CanLost, Some(i as u8));
                }
            }
            if self.has_can_gripper && connected & (1 << u16::from(self.gripper_node)) == 0 {
                self.errors.latch(ErrorCode::CanLost, Some(GRIPPER_ERR_IDX));
            }
            if self.kt_auto {
                self.adopt_driver_kt();
            }
            if self.mode == Mode::Booting {
                self.tool_hold = true;
                self.tool_hold_logged = false;
                self.tool_hold_until =
                    self.tick + u64::from(self.boot.robot.ticks(self.boot.robot.bus.lost_s).max(1));
                // Identity is otherwise polled every few seconds: asked now,
                // the drive answers before anything leaves BOOTING.
                if !self.bus.simulated() && self.gripper_present() {
                    self.bus.queue_poll_override(
                        PollAction::Poll {
                            node: self.gripper_node,
                            kind: par6_bus::PollKind::Identity,
                        },
                        1,
                    );
                }
            }
        }
        if self.tool_hold {
            self.release_tool_hold();
        }
        // The scheduled shots ride their own arm point, not the bus
        // boot: a FLASHING exit re-arms them without re-running the
        // selfcheck above.
        let since_armed = self.tick - self.config_repush_armed_at;
        if self.config_resend_ticks.contains(&since_armed) && !self.bus.is_silent() {
            self.config_repush();
        }
        self.drain_config_resends();
    }

    /// Schedule the clear of every drive and hold drive-reported faults
    /// until its settle has passed.
    fn arm_drive_clear(&mut self) {
        let at = self.tick + BOOT_CLEAR_TICKS;
        self.drive_clear_at = Some(at);
        self.drive_faults_from = at + u64::from(self.boot.robot.ticks(CLEAR_SETTLE_S).max(1)) + 1;
    }

    /// Clear_Error to every drive, faulted or not: a drive whose fault the
    /// latch never saw is still tripped.
    fn clear_every_drive(&mut self) {
        for i in 0..MAX_JOINTS {
            let _ = self
                .bus
                .send_clear_error(self.node_of[i], CLEAR_ERROR_REPEATS);
        }
        if self.has_can_gripper {
            let _ = self
                .bus
                .send_clear_error(self.gripper_node, CLEAR_ERROR_REPEATS);
        }
        for node in &mut self.bus_state.nodes {
            node.error_flags = None;
        }
    }

    /// One full stored-config shot: `bus.boot_config_repeats` passes to
    /// every arm node and the CAN gripper motor (the vendor pushes 4 per
    /// shot; the config key governs the redundancy), one node per tick.
    /// Sent in a single tick, the shot's ~200 frames hold every poll
    /// reply past the stale window and set off the self-heal resends on
    /// top of it.
    fn config_repush(&mut self) {
        for i in 0..MAX_JOINTS {
            self.config_resend_pending |= 1u16 << self.node_of[i];
        }
        if self.has_can_gripper {
            self.config_resend_pending |= 1u16 << self.gripper_node;
        }
    }

    /// Push one node's stored config with the configured redundancy. A
    /// refusal (TX queue full) is counted and the node kept queued for a
    /// retry after the backoff: a node silently left on firmware
    /// defaults is exactly what the shots exist to prevent.
    fn resend_config(&mut self, node: NodeId) {
        let bit = 1u16 << node;
        match self.bus.resend_node_config(node, self.boot.config_repeats) {
            Ok(()) => self.config_resend_pending &= !bit,
            Err(_) => {
                self.config_resend_failures = self.config_resend_failures.saturating_add(1);
                self.config_resend_pending |= bit;
                self.config_resend_retry_at = self.tick + u64::from(self.tx_fault_latch_ticks);
            }
        }
    }

    /// Push one owed node per tick once the bus is not silent and the
    /// last refusal's backoff has passed.
    fn drain_config_resends(&mut self) {
        if self.config_resend_pending == 0
            || self.bus.is_silent()
            || self.tick < self.config_resend_retry_at
        {
            return;
        }
        let node = self.config_resend_pending.trailing_zeros() as NodeId;
        self.resend_config(node);
    }

    /// Rebuild the torque scale around the drivers' own torque constants
    /// (`kt_source = "auto"`, the boot cmd-33 fetch): the fetched value
    /// governs, config is the fallback for a driver that did not answer.
    ///
    /// Boot one-shot, by which tick the backend's boot replies have been
    /// published through `drain_rx`. It runs while the core is still
    /// BOOTING — enable is refused there — so no torque command can have
    /// gone out on the config factor. `nodes[i].kt_nm_a` rides the
    /// snapshot, so `Some` vs `None` is the per-joint provenance.
    ///
    /// A non-positive, non-finite, or out-of-family reply is REJECTED,
    /// not adopted: the factor divides by kt, so garbage here scales
    /// every commanded torque, every gravity feedforward and every
    /// reported `tau`. "Out of family" means more than
    /// [`KT_FAMILY_FACTOR`]× from the config value in either direction —
    /// a real driver's calibration differs from the config by percent,
    /// not by multiples, and a multiple-off answer is a corrupt reply or
    /// a mis-flashed driver, either of which the config value serves
    /// better than adopting.
    fn adopt_driver_kt(&mut self) {
        const KT_FAMILY_FACTOR: f64 = 3.0;
        for i in 0..MAX_JOINTS {
            let cal = self.torque_cal[i];
            let kt = self.bus_state.nodes[usize::from(self.node_of[i])]
                .kt_nm_a
                .map(f64::from)
                .filter(|kt| kt.is_finite() && *kt > 0.0)
                .filter(|kt| {
                    let in_family = *kt <= cal.kt_nm_a * KT_FAMILY_FACTOR
                        && *kt >= cal.kt_nm_a / KT_FAMILY_FACTOR;
                    if !in_family {
                        log::warn!(
                            "J{i}: driver kt {kt} Nm/A rejected (config {} Nm/A; \
                             outside the {KT_FAMILY_FACTOR}x family band)",
                            cal.kt_nm_a
                        );
                    }
                    in_family
                });
            match kt {
                Some(kt) => {
                    self.torque_ma_factor[i] = cal.factor(kt);
                    log::info!("J{i}: kt {kt} Nm/A (driver)");
                }
                None => log::warn!(
                    "J{i}: kt {} Nm/A (config; no usable driver reply)",
                    cal.kt_nm_a
                ),
            }
        }
    }

    // ------------------------------------------------------------ commands

    fn estop_condition(&self) -> bool {
        self.hw_estop || self.soft_estop
    }

    fn apply_command(&mut self, cmd: RtCommand) {
        match cmd {
            // Only the drive's own tool fitted ends the hold; a mode change
            // out of it would run the arm on another tool's model.
            RtCommand::SetMode(Mode::Idle) if self.tool_hold => {
                log::warn!("mode request Idle refused: waiting for the gripper drive's tool");
            }
            RtCommand::SetMode(target) => {
                if let Err(e) = self.request_mode(target) {
                    log::warn!("mode request {target:?} refused: {e:?}");
                }
            }
            RtCommand::Enable => {
                // Counted whether granted or refused: the counter is what
                // ties the published `state` to THIS request.
                self.enable_seq += 1;
                if self.mode == Mode::Booting {
                    // ENABLED before the bus selfcheck lets the command
                    // plane accept motion the transition table then
                    // refuses — every working mode is unreachable from
                    // BOOTING, so the command dies at setup instead.
                    log::warn!("enable refused: the core is still BOOTING");
                } else if self.estop_condition() || self.errors.any_hard() {
                    log::warn!("enable refused: e-stop or errors active");
                } else {
                    self.state = ArmState::Enabled;
                }
            }
            RtCommand::Disable => self.state = ArmState::Disabled,
            RtCommand::ClearErrors => self.begin_clear(),
            RtCommand::SetSoftEstop(on) => self.soft_estop = on,
            RtCommand::AssertParked => {
                log::info!("human park assertion received (arms FLASHING entry)");
                self.park_asserted = true;
            }
            RtCommand::Jog { speeds, accel } => {
                if self.mode == Mode::Jog {
                    if self.jog_accel_scale != accel {
                        self.jog.set_accel_scale(accel);
                        self.jog_accel_scale = accel;
                    }
                    self.jog.command(&speeds);
                    self.jog_active = true;
                    self.jog_released = false;
                    self.jog_joints = joint_mask(&speeds);
                }
            }
            RtCommand::JogRelease => {
                self.jog.release();
                self.jog_active = false;
                self.jog_released = true;
                self.jog_joints = 0;
            }
            RtCommand::StreamRelease => {
                if self.mode == Mode::Stream {
                    if self.stream_is_shaped {
                        self.stream_shaped.release();
                    } else {
                        self.stream.release();
                    }
                    self.stream_released = true;
                    self.stream_carry.2 = 0;
                }
            }
            RtCommand::ExecSetPaused(paused) => self.exec.set_paused(paused),
            RtCommand::ExecSetSpeedScale(scale) => {
                if !self.exec.set_speed_scale(scale) {
                    log::warn!("invalid queued execution scale: {scale}");
                }
            }
            RtCommand::ExecFlush => {
                let n = self.exec.flush();
                log::info!("EXEC flush discarded {n} samples");
            }
            RtCommand::ExecStop => match self.mode {
                Mode::Exec => self.exec.begin_stop(),
                // A referencing seek has no path to brake along, and it
                // leaves the arm unreferenced: a stop aborts it to IDLE,
                // whose law is zero-velocity on an unhomed arm.
                Mode::Homing => {
                    if let Err(e) = self.request_mode(Mode::Idle) {
                        log::warn!("stop: HOMING → IDLE refused: {e:?}");
                    }
                    self.exec.flush();
                }
                _ => {
                    let n = self.exec.flush();
                    log::info!("EXEC stop outside EXEC discarded {n} samples");
                }
            },
            RtCommand::Hold => match self.mode {
                Mode::Jog => self.rest_into_hold(self.q_target),
                Mode::Stream => self.rest_into_hold(self.stream_commanded),
                _ => {}
            },
            RtCommand::Gripper(fw) => {
                if self.has_can_gripper {
                    let at = self.bus_state.gripper.reply.map_or(0, |r| r.position);
                    self.gripper_gate.set(fw);
                    self.gripper_settle.arm_move(self.tick, fw.position, at);
                }
            }
            RtCommand::GripperCalibrate => {
                if self.has_can_gripper {
                    self.gripper_gate.reset_to_poll();
                    self.calibrate_pending = true;
                    self.gripper_settle.arm_calibrate(self.tick);
                }
            }
            RtCommand::GripperStop => {
                if self.has_can_gripper {
                    self.gripper_halt_in_place();
                }
            }
            RtCommand::GripperIdle => {
                if self.has_can_gripper {
                    self.gripper_gate.idle();
                    self.gripper_settle.arm_idle(self.tick);
                }
            }
            RtCommand::SetGravityComp(on) => {
                self.gravity_comp = on;
                // After a program finishes EXEC keeps holding the last
                // sample under the position loop, so a compensation
                // request would otherwise change nothing the arm can
                // feel: the client asked to float and the arm stays
                // rigid. Hand back to IDLE, whose law is the float. A
                // program still playing keeps EXEC — its law adds G(q)
                // on top of the plan.
                if on && self.mode == Mode::Exec && self.exec.is_holding_after_completion() {
                    if let Err(e) = self.request_mode(Mode::Idle) {
                        log::warn!("gravity comp: EXEC hold → IDLE refused: {e:?}");
                    }
                }
            }
            RtCommand::SetPayload { mass, com, inertia } => {
                self.payload = (mass, com, inertia);
                self.gravity.set_payload(mass, com, inertia);
                // The momentum it integrated was another arm's.
                self.observer.reset();
            }
            RtCommand::WriteIo { port, value } => self.set_io_output(port, value),
            RtCommand::SetCanId { node, new_id } => match self.bus.set_can_id(node, new_id) {
                Ok(()) => log::warn!(
                    "node {node} told to answer as {new_id}: the running config still \
                     addresses {node} — update the config and restart the daemon"
                ),
                Err(e) => log::error!("set_can_id on node {node} refused: {e}"),
            },
            RtCommand::SaveConfig { node } => match self.bus.save_config(node) {
                Ok(()) => log::info!("node {node} asked to save its configuration"),
                Err(e) => log::error!("save_config on node {node} refused: {e}"),
            },
            RtCommand::SetToolId { node, tool_id } => {
                match self
                    .bus
                    .set_tool_id(node, tool_id)
                    .and_then(|()| self.bus.save_config(node))
                {
                    Ok(()) => {
                        log::info!("node {node} told it is tool {tool_id}, and asked to save it")
                    }
                    Err(e) => log::error!("set_tool_id on node {node} refused: {e}"),
                }
            }
            RtCommand::RescanBus => {
                if self.bus.is_silent() {
                    log::warn!("bus rescan skipped: the bus is silent (FLASHING)");
                } else {
                    self.scan_next = Some(0);
                    self.scan_settle = 0;
                }
            }
            RtCommand::RetuneNode { node, tune } => {
                match self.bus.retune_node(node, &tune, self.boot.config_repeats) {
                    Ok(()) => {
                        // Homing restores "normal" limits on its way out;
                        // those are now the tuned ones.
                        self.homing.retune(node, &tune);
                        log::info!("node {node} retuned (drive gains/limits pushed)");
                    }
                    Err(e) => log::error!("retune of node {node} refused: {e}"),
                }
            }
        }
    }

    /// Read and debounce every declared input.
    ///
    /// The vendor debounces its general inputs with the same
    /// five-consecutive-reads filter it uses on the e-stop, so a
    /// contact bounce cannot be seen by a client polling STATUS at
    /// 50 Hz; the first-read seeding matters here too, because an
    /// unseeded filter would publish LOW for the first four ticks of
    /// an input that was high the whole time.
    fn read_io_inputs(&mut self) {
        if self.n_io_inputs == 0 {
            return;
        }
        let mut raw = [0u8; MAX_IO_LINES];
        let raw = &mut raw[..self.n_io_inputs];
        self.io.read_inputs(raw);
        for (i, level) in raw.iter().enumerate() {
            self.io_lines[i] = u8::from(self.io_debounce[i].update(*level != 0));
        }
    }

    /// Drive the outputs when a level has moved since the last write.
    fn drive_io_outputs(&mut self) {
        if !self.io_out_dirty {
            return;
        }
        let start = self.n_io_inputs;
        self.io
            .write_outputs(&self.io_lines[start..start + self.n_io_outputs]);
        self.io_out_dirty = false;
    }

    /// Set one output by `[io]` port index. Out-of-range ports are
    /// refused by the command plane against the same declared count, so
    /// reaching one here is a wiring bug rather than a client error.
    fn set_io_output(&mut self, port: u8, value: u8) {
        let port = usize::from(port);
        if port >= self.n_io_outputs {
            log::error!(
                "write_io port {port} past the {} declared outputs",
                self.n_io_outputs
            );
            return;
        }
        let slot = self.n_io_inputs + port;
        let level = u8::from(value != 0);
        if self.io_lines[slot] != level {
            self.io_lines[slot] = level;
            self.io_out_dirty = true;
        }
    }

    /// Mode transition request with the gates applied in order:
    /// maintenance park assertion, SAFETY_STOP/IDLE unconditional
    /// reachability, then enabled ∧ no-errors ∧ homed-if-motion.
    fn request_mode(&mut self, target: Mode) -> Result<(), GateRefusal> {
        if target == self.mode {
            // A STREAM request while STREAM is braking to rest resumes
            // the session where the tracker is, rather than bouncing
            // through IDLE and re-seeding the tracker at the measured
            // pose: the measurement trails what the drive is holding by
            // its settle, and a re-seed there is a position step the
            // drive rings on — measured on the sim rig, that ring is
            // what kept a standoff placement from ever reading as
            // arrived.
            if target == Mode::Stream && self.stream_released {
                self.stream_released = false;
                self.stream_last_rx_tick = self.tick;
            }
            return Ok(());
        }
        // Never request targets: BOOTING is boot-only, ACTIVE_ERROR is a
        // reaction state.
        if matches!(target, Mode::Booting | Mode::ActiveError) {
            return Err(GateRefusal::InvalidTransition);
        }
        if matches!(target, Mode::HandGuiding | Mode::Impedance) {
            return Err(GateRefusal::NotImplemented);
        }
        let allowed = match self.mode {
            Mode::Booting => matches!(target, Mode::Idle | Mode::SafetyStop),
            Mode::Idle => true,
            Mode::ActiveError => matches!(target, Mode::Idle | Mode::Flashing | Mode::SafetyStop),
            Mode::SafetyStop => target == Mode::Idle,
            // Working modes (incl. FLASHING as the maintenance working
            // mode): only IDLE and SAFETY_STOP.
            _ => matches!(target, Mode::Idle | Mode::SafetyStop),
        };
        if !allowed {
            return Err(GateRefusal::InvalidTransition);
        }
        match target {
            // →IDLE always allowed; SAFETY_STOP always reachable, no checks.
            Mode::Idle | Mode::SafetyStop => {}
            // Maintenance exemption: FLASHING skips enabled/errors/homed,
            // gated ONLY on the human park assertion.
            Mode::Flashing => {
                if !self.park_asserted {
                    return Err(GateRefusal::ParkAssertionRequired);
                }
            }
            _ => {
                if self.state != ArmState::Enabled {
                    return Err(GateRefusal::NotEnabled);
                }
                if self.errors.any_hard() {
                    return Err(GateRefusal::ErrorsActive);
                }
                // JOG is deliberately absent: an arm can need jogging clear
                // of an obstruction before it can be homed at all, and a
                // jog asks only for a direction and a speed — nothing about
                // it is expressed in absolute coordinates. STREAM and EXEC
                // do target absolute positions, so they still need a
                // reference. The soft-limit brake bounds an unhomed jog the
                // same as any other.
                let needs_home = matches!(target, Mode::Stream | Mode::Exec);
                if needs_home && !self.homed {
                    self.not_homed_refused = true;
                    return Err(GateRefusal::NotHomed);
                }
            }
        }
        self.enter_mode(target);
        Ok(())
    }

    /// Where a jog or stream session ends: holding `at` — the pose the
    /// session last commanded, which is what the drive is already holding
    /// (re-seeding at the measurement instead is a position step the drive
    /// rings on) — under EXEC's position loop, the same hold a finished
    /// program rests in. IDLE instead when the arm may not be held: its
    /// law is zero-velocity there, because the gravity float needs homed ∧
    /// enabled. A deliberate float is `SetGravityComp(true)`, which lets a
    /// resting EXEC go.
    fn rest_into_hold(&mut self, at: [f64; MAX_JOINTS]) {
        let may_hold = self.homed && self.state == ArmState::Enabled && !self.errors.any_hard();
        if !may_hold {
            self.enter_mode(Mode::Idle);
            return;
        }
        self.leave_mode(Mode::Exec);
        self.exec.activate(&at);
        self.hb_silence = 0;
        self.mode = Mode::Exec;
    }

    fn enter_mode(&mut self, target: Mode) {
        self.leave_mode(target);
        match target {
            Mode::Homing => {
                self.homed = false;
                self.ranges_due = None;
                self.ranges
                    .disarm_all(&mut self.bus, &mut self.bus_state.nodes);
                self.ref_check_sum = [0.0; MAX_JOINTS];
                self.ref_check_n = 0;
                self.homing.start(&mut self.bus);
            }
            Mode::Jog => {
                self.jog.activate(&self.q);
                self.jog_active = false;
                self.jog_released = false;
                self.jog_joints = 0;
                self.jog_blocked = 0;
            }
            Mode::Exec => {
                self.exec.activate(&self.q);
                self.hb_silence = 0;
            }
            Mode::Stream => {
                self.stream.activate(&self.q);
                self.stream_shaped.activate(&self.q);
                self.stream_carry.2 = 0;
                self.stream_commanded = self.q;
                // Until a setpoint says otherwise, a stream is
                // joint-space and gets the rate limiter.
                self.stream_is_shaped = false;
                self.stream_released = false;
                self.stream_last_rx_tick = self.tick;
                self.stream_window_pos = 0;
                self.stream_window_applied = 0;
                self.stream_sent_base = self.stream_sent.load(Ordering::Relaxed);
                self.stream_success = 0.0;
                self.stream_discard = 0.0;
                // Seeding the filter at the measured pose is what keeps a
                // filtered session from starting with a ramp out of
                // whatever the last session left behind.
                self.stream_filt = self.q;
                // The raw target starts at the pose too, so the per-tick
                // filter step has nothing to chase before the first
                // setpoint arrives.
                self.q_target = self.q;
            }
            Mode::Flashing => {
                log::info!("entering FLASHING: bus-silent maintenance window");
                self.bus.set_silent(true);
            }
            _ => {}
        }
        self.mode = target;
    }

    /// Exit side effects of the CURRENT mode, given the target.
    fn leave_mode(&mut self, target: Mode) {
        match self.mode {
            Mode::Homing if self.homing.active() => {
                // A user-requested exit mid-sequence aborts: references
                // are partially applied, so homing is invalidated.
                self.homing.abort(&mut self.bus);
                self.homed = false;
                if self.has_can_gripper {
                    self.gripper_gate.force_idle(self.homing.last_fw_cmd());
                    self.gripper_settle.disarm();
                }
            }
            Mode::Flashing => {
                self.bus.set_silent(false);
                // The silent window must not read as a mass disconnect.
                self.bus.rebase_freshness();
                // ... which also masks every real power-cycle or reflash
                // that happened during it from the reconnect path, so
                // the exit pushes the stored config itself — one pass
                // now, then the re-armed 50/150/300 shots. The silence
                // tripped every drive's watchdog on purpose; that trip
                // is cleared the way a boot's is.
                self.config_repush();
                self.config_repush_armed_at = self.tick;
                self.arm_drive_clear();
                if self.flash.flashed() {
                    log::info!("firmware was flashed: homing invalidated");
                    self.homed = false;
                }
                if self.has_can_gripper {
                    // A reflashed or power-cycled gripper driver may hold
                    // whatever its NVM state says; the announcement runs
                    // on the first non-silent ticks after exit.
                    self.gripper_gate.force_idle(None);
                    self.gripper_settle.disarm();
                }
            }
            // A stop cut short still owes its flush: the samples it was
            // braking out of belong to a cancelled program, which the next
            // EXEC entry — the hold a jog or stream ends in — would play.
            Mode::Exec if self.exec.is_stopping() => self.exec.finish_stop(),
            Mode::Stream => {
                // Only the Stream arm drains the latest-wins slot, so a
                // setpoint published in the tick this session ended would
                // stay FRESH indefinitely and retarget the NEXT session's
                // first tick toward an abandoned pose — one the admission
                // gate never re-checked against the current world.
                let _ = self.stream_rx.take();
            }
            _ => {}
        }
        // The park assertion is one-shot: consumed by FLASHING entry,
        // dropped by any other transition.
        self.park_asserted = false;
        let _ = target;
    }

    /// The user clear sequence: Clear_Error ×3 to each
    /// faulted node (+ gripper), stale per-type flags zeroed, lost
    /// latches reset, then the settle countdown that outlasts the poll
    /// cycle before the latch wipes.
    fn begin_clear(&mut self) {
        // Once per NODE, not once per error entry: a node with several
        // latched fault types would otherwise get a triple apiece, and a
        // full error list can run to ~99 frames in a single tick — past
        // the classic-CAN budget, with the overflow dropped silently.
        let mut cleared: u32 = 0;
        for entry in self.errors.list().as_slice() {
            let Some(j) = entry.joint else { continue };
            let node = if usize::from(j) < MAX_JOINTS {
                self.node_of[usize::from(j)]
            } else {
                self.gripper_node
            };
            let bit = 1u32 << u32::from(node);
            if cleared & bit != 0 {
                continue;
            }
            cleared |= bit;
            let _ = self.bus.send_clear_error(node, CLEAR_ERROR_REPEATS);
            self.bus.clear_lost_latch(node);
        }
        if self.has_can_gripper && cleared & (1u32 << u32::from(self.gripper_node)) == 0 {
            let _ = self
                .bus
                .send_clear_error(self.gripper_node, CLEAR_ERROR_REPEATS);
        }
        // Zero the stale per-type flags so only a fresh report (with its
        // live fault bit) can re-latch — fixes the two-press race.
        for node in &mut self.bus_state.nodes {
            node.error_flags = None;
        }
        self.not_homed_refused = false;
        // Subsystem flags that `check_errors` re-asserts every tick have
        // to go with the latch, or the clear is undone before the settle
        // countdown even finishes.
        self.homing.clear_faults();
        self.errors.begin_clear();
    }

    // ------------------------------------------------------------ state

    fn drain_and_derive(&mut self) {
        match self.bus.drain_rx(&mut self.bus_state) {
            Ok(_) => self.bus_faults.rx.healthy(),
            Err(e) => {
                self.bus_rx_failures = self.bus_rx_failures.saturating_add(1);
                if let Some(n) = self.bus_faults.rx.admit(self.tick) {
                    log::warn!("bus RX drain failed: {e} (+{n} suppressed)");
                }
            }
        }
        if !self.has_can_gripper {
            // No driven tool is fitted, so whatever answers on its node — a
            // reply in flight as the jaw came off, or a drive nothing here
            // drives — reads nothing on the arm. Which tool it says it is
            // stays: that is how the tool on the arm is known.
            let node = &mut self.bus_state.nodes[usize::from(self.gripper_node)];
            *node = par6_bus::NodeState {
                device_info: node.device_info,
                identity: node.identity,
                ..Default::default()
            };
            self.bus_state.gripper = par6_bus::GripperState::default();
        }
        for i in 0..MAX_JOINTS {
            let node = &self.bus_state.nodes[usize::from(self.node_of[i])];
            if let Some(pos) = node.position_ticks {
                if !self.sector_done[i] {
                    // Boot sector selection from the first (wrapped)
                    // encoder reading, before any position conversion.
                    self.conv[i].determine_sector(pos);
                    self.sector_done[i] = true;
                }
                self.q[i] = self.conv[i].joint_rad(pos);
            }
            if let Some(spd) = node.speed_ticks_s {
                self.qd[i] = self.conv[i].joint_speed_rad_s(f64::from(spd));
            }
            if let Some(cur) = node.current_ma {
                self.tau[i] = f64::from(cur) / self.torque_ma_factor[i];
            }
        }
        if !self.filters_seeded {
            if self.sector_done.iter().all(|&d| d) {
                self.q_filt = self.q;
                self.qd_filt = self.qd;
                self.tau_filt = self.tau;
                self.filters_seeded = true;
            }
        } else {
            for i in 0..MAX_JOINTS {
                self.q_filt[i] += MEAS_FILTER_ALPHA * (self.q[i] - self.q_filt[i]);
                self.qd_filt[i] += MEAS_FILTER_ALPHA * (self.qd[i] - self.qd_filt[i]);
                self.tau_filt[i] += MEAS_FILTER_ALPHA * (self.tau[i] - self.tau_filt[i]);
            }
        }
        let held = self.release_rest_ref.is_some_and(|reference| {
            self.q
                .iter()
                .zip(reference.iter())
                .all(|(q, r)| (q - r).abs() <= RELEASE_REST_BAND_RAD)
        });
        let mut fresh = true;
        for i in 0..MAX_JOINTS {
            let node = &self.bus_state.nodes[usize::from(self.node_of[i])];
            fresh &= node.position_ticks.is_some()
                && node.position_generation != self.release_rest_generation[i];
            self.release_rest_generation[i] = node.position_generation;
        }
        if held && fresh {
            self.release_rest_streak = self.release_rest_streak.saturating_add(1);
        } else if held {
            // Rest is evidence about now: a joint that went quiet voids it.
            self.release_rest_streak = 0;
        } else {
            self.release_rest_ref = Some(self.q);
            self.release_rest_streak = 0;
        }
    }

    /// Halt the jaws where they are: re-target the freshest reported jaw
    /// byte with the standing command's speed/current, so the firmware —
    /// already inside its own tolerance — holds instead of travelling.
    ///
    /// The byte is read RT-side: routing a snapshot byte back through the
    /// command plane would race the reply stream and stop at a stale
    /// position. An uncalibrated gripper's byte is not a pose (the
    /// firmware maps it to fully open, so a naive stop would fling the
    /// jaws), and no standing command means no speed/current budget to
    /// hold with. Both degrade to a release; any calibrated byte, 0 and
    /// 255 included, is a legitimate hold target.
    /// Halt the jaws where they are, re-targeting the freshest jaw byte.
    ///
    /// The byte is read RT-side: routing a snapshot byte back through the
    /// command plane would race the reply stream and stop at a stale
    /// position. An uncalibrated gripper reports 0, which the firmware maps
    /// to fully open, so a naive stop would fling the jaws open; and with
    /// no standing command there is no speed/current budget to hold with.
    /// Both degrade to a release, which really does let go, so the action
    /// bit drops and the echo answers it.
    fn gripper_halt_in_place(&mut self) {
        match self.bus_state.gripper.reply {
            Some(r) if r.calibrated && self.gripper_gate.has_standing() => {
                self.gripper_gate.stop_at(r.position);
                self.gripper_settle.arm_hold(self.tick);
            }
            _ => {
                self.gripper_gate.idle();
                self.gripper_settle.arm_idle(self.tick);
            }
        }
    }

    // ------------------------------------------------------------ errors

    fn check_errors(&mut self, health: LoopHealth) {
        // E-stop: hardware line (debounced, first-read seeded) and the
        // software flag, distinct hard-latching keys. Motors stay
        // energized — the reaction below is the ACTIVE_ERROR zero-velocity
        // hold, never a CAN ESTOP frame.
        if self.hw_estop {
            self.errors.latch(ErrorCode::Estop, None);
        }
        if self.soft_estop {
            self.errors.latch(ErrorCode::SwEstop, None);
        }
        // The jaws are the one axis ACTIVE_ERROR's hold does not reach:
        // the gate would go on driving a standing grip toward a target
        // the arm is no longer travelling to. Either source halts them
        // where they are — the same standstill the arm gets, and the same
        // halt-in-place the tool's `stop` verb runs. Not a release:
        // dropping whatever is clamped at the moment nobody is in control
        // is its own hazard, and freeing the jaws is the operator's own
        // act through the tool's `release` verb. Only a live grip is
        // halted, so nothing re-arms jaws that were already let go.
        let estop = self.estop_condition();
        if estop && !self.estop_standing && self.has_can_gripper && self.gripper_gate.holding() {
            self.gripper_halt_in_place();
        }
        self.estop_standing = estop;

        // Loop degradation bands.
        self.errors.condition(
            ErrorCode::LoopDegraded,
            None,
            health == LoopHealth::Degraded,
        );
        if health == LoopHealth::Critical {
            self.errors.latch(ErrorCode::LoopCritical, None);
        }

        // Motor-bus controller state: bus-off is a hard latch (nothing
        // reaches the drives until the kernel restarts the interface),
        // error-passive the self-clearing warning on the way there.
        let link = self.bus.link_health();
        if link.state == par6_bus::LinkState::BusOff
            || link.bus_off_events != self.bus_off_events_seen
        {
            // Frames were lost either way, whether or not the kernel's
            // auto-restart already brought the controller back.
            self.bus_off_events_seen = link.bus_off_events;
            self.errors.latch(ErrorCode::BusOff, None);
        }
        self.errors.condition(
            ErrorCode::LinkErrorPassive,
            None,
            link.state == par6_bus::LinkState::ErrorPassive,
        );

        // Collision: the observer's estimate against each joint's
        // thresholds while the arm is commanded to move, judged only where
        // the estimate means something — referenced, enabled, the drives
        // tracking a motion of the core's own, the observer settled. The
        // commanded speed is last tick's, as the measurement is.
        let active = self.homed
            && self.state == ArmState::Enabled
            && matches!(self.mode, Mode::Jog | Mode::Stream | Mode::Exec)
            && self.observer.settled();
        let moving = CollisionMonitor::moving(&self.qd_target);
        self.collision.step(active, moving, &self.tau_ext);
        let stop = self.collision.mode() == CollisionMode::Stop;
        for i in 0..MAX_JOINTS {
            let joint = Some(i as u8);
            let collided = self.collision.collision(i);
            if stop && collided {
                self.errors.latch(ErrorCode::Collision, joint);
            }
            self.errors
                .condition(ErrorCode::CollisionWarning, joint, !stop && collided);
            self.errors
                .condition(ErrorCode::Contact, joint, self.collision.contact(i));
        }

        // A ringing loop: its gains drop at once, and the latch holds the
        // arm on them.
        let ringing = self.ring.step(&self.qd);
        let driven = self.state == ArmState::Enabled
            && matches!(self.mode, Mode::Jog | Mode::Stream | Mode::Exec);
        for (i, rings) in ringing.into_iter().enumerate() {
            if driven && rings && !self.calmed[i] {
                self.calmed[i] = true;
                self.retune_joint(i, CALM_GAIN_SHARE);
                self.errors.latch(ErrorCode::Oscillation, Some(i as u8));
            }
        }
        // A held joint's limit cycle: the latch's hold closes no position
        // loop, which is what ends it.
        let mut load = [0.0; MAX_JOINTS];
        for (i, joint) in self.boot.robot.joints.iter().enumerate().take(MAX_JOINTS) {
            let factor = self.torque_ma_factor[i].abs();
            if self.mirror.qd[i] != 0.0 || factor == 0.0 {
                self.hold_cycle.reset(i);
                continue;
            }
            load[i] = self.tau[i] * factor / joint.ilim_ma;
        }
        for (i, cycling) in self.hold_cycle.step(&load).into_iter().enumerate() {
            if driven && cycling {
                self.errors.latch(ErrorCode::Oscillation, Some(i as u8));
            }
        }

        if !self.bus.is_silent() {
            // A sustained TX-failure streak is a disconnect: the arm has
            // stopped receiving commands even if RX freshness still reads
            // green (e.g. a full TX queue while polls trickle through).
            // Latched on the freshness lost window via the per-node
            // disconnect keys. Home references stay valid — the encoders
            // were never lost; if RX actually goes silent too, the
            // freshness path below invalidates homing as usual.
            if self.tx_fail_streak >= self.tx_fault_latch_ticks {
                for i in 0..MAX_JOINTS {
                    self.errors.latch(ErrorCode::CanLost, Some(i as u8));
                }
                if self.has_can_gripper {
                    self.errors.latch(ErrorCode::CanLost, Some(GRIPPER_ERR_IDX));
                }
            }
            if self.has_can_gripper && self.gripper_tx_fail_streak >= self.tx_fault_latch_ticks {
                self.errors.latch(ErrorCode::CanLost, Some(GRIPPER_ERR_IDX));
            }
            // Freshness: stale warns (self-clears), lost latches; any
            // disconnect while homed invalidates homing.
            for i in 0..MAX_JOINTS {
                self.freshness_check(self.node_of[i], i as u8);
            }
            if self.has_can_gripper {
                self.freshness_check(self.gripper_node, GRIPPER_ERR_IDX);
            }
            // Reconnect path: nodes whose stale→fresh edge happened in
            // this drain are owed their stored config, one per tick — a
            // bus-wide hiccup reconnects every node in the same tick.
            self.config_resend_pending |= self.bus_state.reconnected_mask;
            // Per-type motor fault flags, trusted only while the node's
            // per-frame live fault bit is set (live-bit gating).
            let drive_faults = self.tick >= self.drive_faults_from;
            if drive_faults {
                for i in 0..MAX_JOINTS {
                    self.motor_flag_check(self.node_of[i], i as u8);
                }
            }
            if self.has_can_gripper && drive_faults {
                self.motor_flag_check(self.gripper_node, GRIPPER_ERR_IDX);
                let g = &self.bus_state.gripper;
                if g.live_error_bit {
                    if let Some(r) = g.reply {
                        if r.temperature_error || r.timeout_error || r.estop_error {
                            self.errors
                                .latch(ErrorCode::GripperFault, Some(GRIPPER_ERR_IDX));
                        }
                    }
                }
            }
        }

        // EXEC link watchdog: heartbeat silence while samples pending. Not
        // while a stop brakes: the planner stopped feeding a program it
        // cancelled, and the samples still in the ring are the ones the
        // brake is about to discard — a link fault there would drop the
        // arm on a stop the daemon itself asked for.
        if self.mode == Mode::Exec {
            if self.heartbeat.swap(false, Ordering::Relaxed) {
                self.hb_silence = 0;
            } else {
                self.hb_silence = self.hb_silence.saturating_add(1);
            }
            if self.exec.samples_remaining() > 0
                && !self.exec.is_stopping()
                && self.hb_silence >= self.hb_timeout_ticks
            {
                self.errors.latch(ErrorCode::ExecLinkLost, None);
            }
        }

        // Stream watchdog. Not while the stream is RELEASING: a release
        // discards incoming setpoints by design, so `stream_last_rx_tick`
        // cannot advance, and a brake that outlasts the timeout would
        // latch a link fault on a stream the daemon itself told to stop.
        if self.mode == Mode::Stream
            && !self.stream_released
            && self.tick.saturating_sub(self.stream_last_rx_tick)
                >= u64::from(self.stream_timeout_ticks)
        {
            self.errors.latch(ErrorCode::RtiLinkLost, None);
        }

        // A drive that dropped the range it had confirmed has restarted:
        // its count, and the arm's reference with it, are gone.
        if let Some(j) = self.ranges.watch(&self.bus_state.nodes) {
            log::warn!(
                "J{}: its drive dropped the range it had confirmed, so it restarted: homing \
                 invalidated",
                j + 1
            );
            self.errors.latch(ErrorCode::RangeLost, Some(j as u8));
            self.homed = false;
            self.ranges_due = None;
        }
        if let Some(due) = self.ranges_due {
            match self.ranges.unconfirmed() {
                None => {
                    log::info!("every drive confirmed its range: homed");
                    self.homed = true;
                    self.not_homed_refused = false;
                    self.ranges_due = None;
                }
                Some(j) if self.tick >= due => {
                    log::warn!(
                        "J{}: its drive never confirmed its range (no par6 firmware cmd 44?): \
                         the arm stays unhomed",
                        j + 1
                    );
                    self.errors.latch(ErrorCode::RangeNotArmed, Some(j as u8));
                    self.ranges_due = None;
                }
                Some(_) => {}
            }
        }

        // Homing-failed warnings track the per-joint statuses.
        let statuses = *self.homing.statuses();
        for (i, s) in statuses.iter().enumerate() {
            self.errors.condition(
                ErrorCode::HomingFailed,
                Some(i as u8),
                *s == crate::state::HomingJointStatus::Failed,
            );
        }
        if self.homing.calibration_failed() {
            self.errors
                .latch(ErrorCode::GripperCalibrationFailed, Some(GRIPPER_ERR_IDX));
        }
        self.errors
            .condition(ErrorCode::NotHomed, None, self.not_homed_refused);

        // Reactions.
        if self.errors.any_hard() {
            if self.mode != Mode::Booting {
                self.state = ArmState::Disabled;
            }
            // SAFETY_STOP outranks the reaction: its limp law is what a
            // hard error during a protective stop must keep ending on,
            // not ACTIVE_ERROR's hold.
            if !matches!(
                self.mode,
                Mode::ActiveError | Mode::Flashing | Mode::SafetyStop
            ) {
                log::warn!("hard error: mode {:?} -> ActiveError", self.mode);
                // Through the transition hooks: an active homing
                // sequence aborts and hands the gripper back idle.
                self.enter_mode(Mode::ActiveError);
            }
        } else if self.mode == Mode::ActiveError {
            // Auto-recovery once the latch is clean (state stays DISABLED
            // until the user re-enables).
            self.enter_mode(Mode::Idle);
        }
    }

    fn freshness_check(&mut self, node: NodeId, err_idx: u8) {
        let f = self.bus.freshness(node);
        self.errors
            .condition(ErrorCode::CanStale, Some(err_idx), f == Freshness::Stale);
        if f == Freshness::Lost {
            self.errors.latch(ErrorCode::CanLost, Some(err_idx));
            if self.homed {
                log::warn!("node {node} disconnected: homing invalidated");
                self.homed = false;
            }
        }
        // Self-heal: a node gone quiet may just have dropped its config
        // (brown-out, watchdog reset) — a config resend provokes a reply
        // where plain polls stay unanswered. One shot per silence episode,
        // through the poll slot so the tick's TX budget is untouched;
        // re-armed only by an actual recovery, so a node that is truly
        // gone costs one frame, not one per tick.
        let armed = &mut self.self_heal_armed[usize::from(err_idx)];
        match f {
            Freshness::Fresh => *armed = true,
            Freshness::Stale | Freshness::Lost => {
                if *armed {
                    *armed = false;
                    log::warn!("node {node}: {f:?}; queueing a config resend to provoke recovery");
                    self.bus
                        .queue_poll_override(PollAction::ResendConfig { node }, 1);
                }
            }
            Freshness::Unknown => {}
        }
    }

    fn motor_flag_check(&mut self, node: NodeId, err_idx: u8) {
        let n = &self.bus_state.nodes[usize::from(node)];
        if !n.live_error_bit {
            return;
        }
        let Some(flags) = n.error_flags else { return };
        let joint = Some(err_idx);
        for fault in flags.faults() {
            self.errors.latch(latch_key(fault), joint);
        }
    }

    // ------------------------------------------------------------ dispatch

    /// One node id per tick takes the poll slot with an RTR ping while a
    /// rescan runs; the epoch bumps a few ticks after the last ping so
    /// the answers are in the presence mask before a reader trusts it.
    fn step_scan(&mut self) {
        if let Some(n) = self.scan_next {
            self.bus.queue_poll_override(
                PollAction::Poll {
                    node: n,
                    kind: par6_bus::PollKind::Ping,
                },
                1,
            );
            self.scan_next = if usize::from(n) + 1 < par6_bus::MAX_NODES {
                Some(n + 1)
            } else {
                self.scan_settle = self.scan_settle_ticks;
                None
            };
        } else if self.scan_settle > 0 {
            self.scan_settle -= 1;
            if self.scan_settle == 0 {
                self.scan_epoch = self.scan_epoch.wrapping_add(1);
            }
        }
    }

    fn gravity_applied(&self) -> bool {
        self.homed && self.gravity_comp
    }

    fn dispatch_and_send(&mut self) {
        if self.mode != Mode::Exec {
            self.exec.at_rest();
        }
        if self.mode == Mode::Flashing {
            // Bus-silent: not a single frame, polls included.
            self.mirror = CommandMirror::default();
            self.torque_slew.reset();
            return;
        }
        if self.mode == Mode::Homing {
            // SELF_MANAGED: the homing subsystem fills the complete
            // per-joint command array (idle keep-alives on non-active
            // joints) and the gripper slot.
            let status = self.homing.tick(
                &mut self.bus,
                &mut self.bus_state,
                &mut self.conv,
                &mut self.cmds,
                &mut self.homing_gcmd,
            );
            // Each joint's drive takes its range the tick homing
            // references it, in the count that reference maps.
            let statuses = *self.homing.statuses();
            for (j, status) in statuses.iter().enumerate().take(MAX_JOINTS) {
                if *status == HomingJointStatus::Done && !self.ranges.is_armed(j) {
                    self.ranges
                        .arm(&mut self.bus, &mut self.bus_state.nodes, j, &self.conv[j]);
                }
            }
            self.mirror = CommandMirror::default();
            self.torque_slew.reset();
            self.send_joints();
            self.send_gripper(self.homing_gcmd);
            self.step_scan();
            let _ = self.bus.poll_step();
            match status {
                SeqStatus::Checking => {
                    for (sum, ext) in self.ref_check_sum.iter_mut().zip(self.tau_static) {
                        *sum += ext;
                    }
                    self.ref_check_n += 1;
                }
                SeqStatus::Complete => {
                    let refused = self.check_reference();
                    // Complete only says the sequence ran to its end, not
                    // that it referenced anything: a config whose home
                    // groups omit a joint still completes. Claiming
                    // `homed` then unlocks JOG/STREAM/EXEC on axes whose
                    // absolute position is still the boot sector guess.
                    let statuses = self.homing.statuses();
                    let unreferenced: Vec<usize> = (0..MAX_JOINTS)
                        .filter(|&i| statuses[i] != HomingJointStatus::Done)
                        .collect();
                    if unreferenced.is_empty() && self.ranges.unconfirmed().is_none() {
                        log::info!("homing sequence complete");
                        self.homed = true;
                        self.not_homed_refused = false;
                    } else if unreferenced.is_empty() {
                        log::info!(
                            "homing sequence complete; waiting for every drive to confirm its range"
                        );
                        self.ranges_due = Some(self.tick + u64::from(self.ranges_confirm_ticks));
                    } else if refused {
                        log::warn!("homing sequence FAILED the reference check");
                        self.homed = false;
                    } else {
                        log::warn!(
                            "homing sequence completed without referencing {unreferenced:?}; \
                             the arm stays unhomed"
                        );
                        self.homed = false;
                    }
                    // Exit: full normal config reload for every node.
                    self.config_repush();
                    if self.has_can_gripper {
                        // Homing streamed its own DLC-5 frames (its park
                        // move included), so the firmware is holding a
                        // grip the normal path never commanded — and the
                        // watchdog polls would keep it held forever.
                        self.gripper_gate.force_idle(self.homing.last_fw_cmd());
                        self.gripper_settle.disarm();
                    }
                    self.enter_mode(Mode::Idle);
                }
                SeqStatus::Failed => {
                    log::warn!("homing sequence FAILED");
                    self.homed = false;
                    if self.has_can_gripper {
                        self.gripper_gate.force_idle(self.homing.last_fw_cmd());
                        self.gripper_settle.disarm();
                    }
                    self.enter_mode(Mode::Idle);
                }
                SeqStatus::Running | SeqStatus::Inactive => {}
            }
            return;
        }

        match self.mode {
            Mode::Booting => dispatch::law_booting(&mut self.setpoints),
            Mode::Idle => dispatch::law_idle(
                self.state == ArmState::Enabled,
                self.gravity_applied(),
                &self.g,
                &mut self.setpoints,
            ),
            Mode::ActiveError => {
                dispatch::law_active_error(self.gravity_applied(), &self.g, &mut self.setpoints)
            }
            Mode::SafetyStop => dispatch::law_safety_stop(&mut self.setpoints),
            Mode::Jog => {
                self.jog_blocked =
                    self.jog
                        .tick(&self.q, &mut self.scratch_q, &mut self.scratch_qd);
                self.q_target = self.scratch_q;
                self.qd_target = self.scratch_qd;
                dispatch::law_jog(
                    &self.scratch_q,
                    &self.scratch_qd,
                    self.gravity_applied(),
                    &self.g,
                    self.jog_pack,
                    &mut self.setpoints,
                );
                // A released jog ramps down instead of stopping dead,
                // and JOG is the only mode that ticks the engine, so the
                // mode outlives the release until the ramp AND the arm
                // are at rest: the ramp's rest point is a position hold,
                // and the hold is what brakes an arm still carrying the
                // ramp's velocity (see [`RELEASE_REST_BAND_RAD`]).
                if self.jog_released
                    && self.scratch_qd.iter().all(|v| *v == 0.0)
                    && self.at_measured_rest()
                {
                    self.rest_into_hold(self.scratch_q);
                }
            }
            Mode::Exec => {
                let outcome = self.exec.tick(
                    &self.q,
                    &mut self.scratch_q,
                    &mut self.scratch_qd,
                    &mut self.scratch_tau,
                );
                if let ExecTick::Fault {
                    joint,
                    residual_rad,
                } = outcome
                {
                    // Strict-policy settle timeout: hard error on the joint
                    // that missed; playback froze in a hold, the reaction
                    // lands next tick.
                    self.settle_residual_rad = residual_rad;
                    self.errors.latch(ErrorCode::ExecSettleTimeout, Some(joint));
                }
                self.q_target = self.scratch_q;
                self.qd_target = self.scratch_qd;
                dispatch::law_exec(
                    &self.scratch_q,
                    &self.scratch_qd,
                    &self.scratch_tau,
                    self.gravity_applied(),
                    &self.g,
                    &mut self.setpoints,
                );
            }
            Mode::Stream => {
                let mut applied = false;
                // A releasing stream is braking to rest and must not be
                // retargeted: a setpoint still in flight when the gate
                // refused would otherwise re-accelerate the arm toward
                // the very configuration the refusal was about.
                if self.stream_released {
                    let _ = self.stream_rx.take();
                } else if let Some(sp) = self.stream_rx.take() {
                    if sp.shaped != self.stream_is_shaped {
                        // Handover: the incoming tracker starts from the
                        // target the outgoing one last commanded, so the
                        // switch does not step the arm.
                        let from = self.stream_commanded;
                        if sp.shaped {
                            self.stream_shaped.activate(&from);
                        } else {
                            self.stream.activate(&from);
                        }
                        self.stream_is_shaped = sp.shaped;
                        // The fractions belong to the tracker, so the
                        // new one has to be told them again.
                        self.stream_scale = (f64::NAN, f64::NAN);
                    }
                    // Scale first: the limits have to be in force for
                    // the tick that consumes this target, not the one
                    // after. Only on a change — `set_limits` rewrites
                    // the OTG's whole input block and most streams
                    // never move the sliders at all.
                    if self.stream_scale != (sp.speed, sp.accel) {
                        if self.stream_is_shaped {
                            self.stream_shaped.set_scale(sp.speed, sp.accel);
                        } else {
                            self.stream.set_scale(sp.speed, sp.accel);
                        }
                        self.stream_scale = (sp.speed, sp.accel);
                    }
                    // `q_target` carries the raw request; the filter
                    // sits between it and the executor, so the pair
                    // makes the smoothing visible.
                    self.q_target = sp.q;
                    // A shaped target is already on its profile: the
                    // low-pass would lag it off the path it was computed
                    // to follow, so it goes through untouched.
                    let target = if sp.shaped {
                        self.stream_carry = (sp.q, sp.qd, sp.tick);
                        self.carried_target(true).unwrap_or(sp.q)
                    } else {
                        self.filtered_target(&sp.q)
                    };
                    if self.stream_is_shaped {
                        self.stream_shaped.set_target(&target);
                    } else {
                        self.stream.set_target(&target);
                    }
                    self.stream_last_rx_tick = self.tick;
                    applied = true;
                } else if self.stream_lp_alpha != 0.0 && !self.stream_is_shaped {
                    // The filter is a per-tick coefficient: it keeps
                    // converging on the latest request between setpoints,
                    // so the realized cutoff does not scale with the
                    // client's publish rate.
                    let raw = self.q_target;
                    let target = self.filtered_target(&raw);
                    self.stream.set_target(&target);
                } else if self.stream_is_shaped {
                    if let Some(target) = self.carried_target(false) {
                        self.stream_shaped.set_target(&target);
                    }
                }
                self.stream_window(applied);
                let live: &mut dyn StreamTracker = if self.stream_is_shaped {
                    self.stream_shaped.as_mut()
                } else {
                    self.stream.as_mut()
                };
                live.step(&mut self.scratch_q, &mut self.scratch_qd);
                self.stream_commanded = self.scratch_q;
                if self.stream_faulted() {
                    // The limiter is holding in place instead of
                    // tracking; a stream that silently stops following
                    // its setpoints must become a visible hard error.
                    self.errors.latch(ErrorCode::StreamFault, None);
                }
                dispatch::law_stream(
                    &self.scratch_q,
                    &self.scratch_qd,
                    self.gravity_applied(),
                    &self.g,
                    &mut self.setpoints,
                );
                // A released stream brakes instead of stopping dead, and
                // STREAM is the only mode that ticks this executor, so
                // the mode outlives the release until the ramp AND the
                // arm are at rest — the same contract JOG has. Handing
                // the arm to IDLE while it still carries velocity is what
                // let a refused stream coast on past the keep-out that
                // refused it, and the ramp's rest is not the arm's (see
                // [`RELEASE_REST_BAND_RAD`]).
                if self.stream_released
                    && self.scratch_qd.iter().all(|v| v.abs() <= STREAM_REST_RAD_S)
                    && self.at_measured_rest()
                {
                    self.rest_into_hold(self.scratch_q);
                }
            }
            // HAND_GUIDING/IMPEDANCE are refused at the gate; HOMING and
            // FLASHING returned above. Defensive zero-velocity.
            _ => dispatch::law_booting(&mut self.setpoints),
        }

        // The protective laws must reach the drive this tick, so they are
        // never rate-limited; they snap the slew state instead, which is
        // what makes the mode they hand back to ramp from zero.
        let rate_limit = !matches!(self.mode, Mode::ActiveError | Mode::SafetyStop);
        dispatch::commit(
            &self.setpoints,
            &self.conv,
            &self.torque_ma_factor,
            &mut self.torque_slew,
            rate_limit,
            &mut self.cmds,
            &mut self.mirror,
        );
        self.send_joints();
        let gcmd = if !self.has_can_gripper {
            GripperCommand::NoGripper
        } else if std::mem::take(&mut self.calibrate_pending) {
            // cmd 62 goes out once; the gate then carries the sweep on
            // DLC-0 polls (a repeated cmd 62 would restart it every
            // tick, and any DLC-5 frame would disturb it — including an
            // idle announcement a hand-back armed while this waited).
            self.gripper_gate.reset_to_poll();
            GripperCommand::Calibrate
        } else {
            let calibrated = self.bus_state.gripper.reply.is_some_and(|r| r.calibrated);
            self.gripper_gate.tick(calibrated)
        };
        if self.has_can_gripper {
            self.gripper_settle.tick(
                self.tick,
                self.bus_state.gripper.reply,
                self.bus_state.gripper.live_error_bit,
            );
        }
        self.send_gripper(gcmd);
        self.step_scan();
        let _ = self.bus.poll_step();
    }

    /// The tick's single per-joint send, with its failure log throttled
    /// (see [`FaultLog`]).
    fn send_joints(&mut self) {
        match self.bus.send_joint_commands(&self.cmds) {
            Ok(()) => {
                self.bus_faults.joint_tx.healthy();
                self.tx_fail_streak = 0;
            }
            Err(e) => {
                self.bus_tx_failures = self.bus_tx_failures.saturating_add(1);
                self.tx_fail_streak = self.tx_fail_streak.saturating_add(1);
                if let Some(n) = self.bus_faults.joint_tx.admit(self.tick) {
                    log::warn!("joint TX failed: {e} (+{n} suppressed)");
                }
            }
        }
    }

    /// The tick's gripper-slot send, with its failure log throttled.
    fn send_gripper(&mut self, cmd: GripperCommand) {
        match self.bus.send_gripper(&cmd) {
            Ok(()) => {
                self.bus_faults.gripper_tx.healthy();
                self.gripper_tx_fail_streak = 0;
            }
            Err(e) => {
                self.bus_tx_failures = self.bus_tx_failures.saturating_add(1);
                self.gripper_tx_fail_streak = self.gripper_tx_fail_streak.saturating_add(1);
                if let Some(n) = self.bus_faults.gripper_tx.admit(self.tick) {
                    log::warn!("gripper TX failed: {e} (+{n} suppressed)");
                }
            }
        }
    }

    /// The streamed target as the executor should see it: the raw request
    /// when `stream.lowpass_cutoff_hz` is off, otherwise one step of the
    /// first-order filter.
    fn filtered_target(&mut self, q: &[f64; MAX_JOINTS]) -> [f64; MAX_JOINTS] {
        if self.stream_lp_alpha == 0.0 {
            return *q;
        }
        for (y, x) in self.stream_filt.iter_mut().zip(q.iter()) {
            *y += self.stream_lp_alpha * (x - *y);
        }
        self.stream_filt
    }

    /// Whether the live stream tracker is failing to track.
    fn stream_faulted(&self) -> bool {
        if self.stream_is_shaped {
            self.stream_shaped.faulted()
        } else {
            self.stream.faulted()
        }
    }

    fn stream_window(&mut self, applied: bool) {
        self.stream_window_pos += 1;
        if applied {
            self.stream_window_applied += 1;
        }
        if self.stream_window_pos >= self.stream_window_ticks {
            let sent_now = self.stream_sent.load(Ordering::Relaxed);
            let sent = sent_now.saturating_sub(self.stream_sent_base);
            let applied_n = u64::from(self.stream_window_applied);
            self.stream_success =
                self.stream_window_applied as f32 / self.stream_window_ticks as f32;
            self.stream_discard = if sent > 0 {
                (100.0 * (sent.saturating_sub(applied_n)) as f64 / sent as f64) as f32
            } else {
                0.0
            };
            self.stream_sent_base = sent_now;
            self.stream_window_pos = 0;
            self.stream_window_applied = 0;
        }
    }

    // ------------------------------------------------------------ snapshot

    /// The newest shaped target carried along its velocity to this tick;
    /// `None` for an unstamped one. One that just `landed` late is carried
    /// as far as a target may be; one already commanded that far is left
    /// where it is.
    fn carried_target(&self, landed: bool) -> Option<[f64; MAX_JOINTS]> {
        let (q, qd, tick) = self.stream_carry;
        let ticks = self.tick.saturating_sub(tick);
        if tick == 0 || (!landed && ticks > STREAM_CARRY_TICKS) {
            return None;
        }
        let lead = ticks.min(STREAM_CARRY_TICKS) as f64 * self.dt;
        Some(std::array::from_fn(|j| q[j] + qd[j] * lead))
    }

    /// What the arm says through a motor: once as it becomes homed, once as
    /// a fault latches. A fault speaks first, and a drive that cannot play
    /// stays silent.
    fn sound_cues(&mut self) {
        let Some((node, loudness_ma)) = self.sound else {
            return;
        };
        let now = (self.homed, self.errors.any_hard());
        let Some(before) = self.cued.replace(now) else {
            return;
        };
        let tune: Option<&[Note]> = if now.1 && !before.1 {
            Some(&TUNE_FAULT)
        } else if now.0 && !before.0 {
            Some(&TUNE_HOMED)
        } else {
            None
        };
        if let Some(notes) = tune {
            if let Err(e) = self.bus.play_tune(node, notes, loudness_ma) {
                log::warn!("sound cue not sent: {e}");
            }
        }
    }

    fn publish(&mut self) {
        self.sound_cues();
        let gravity_applied = self.gravity_applied();
        let s = &mut self.snap;
        s.tick = self.tick;
        s.mode = self.mode;
        s.state = self.state;
        s.enable_seq = self.enable_seq;
        s.homed = self.homed;
        s.q = self.q;
        s.qd = self.qd;
        s.tau = self.tau;
        s.q_filtered = self.q_filt;
        s.qd_filtered = self.qd_filt;
        s.tau_filtered = self.tau_filt;
        s.tau_ext = self.tau_static;
        s.tau_observed = self.tau_ext;
        s.torque_ma_factor = self.torque_ma_factor;
        s.q_commanded = self.mirror.q;
        s.qd_commanded = self.mirror.qd;
        s.tau_commanded = self.mirror.tau;
        s.gravity_comp = gravity_applied;
        s.bus_nodes = self.bus.connected_nodes();
        s.bus_simulated = self.bus.simulated();
        s.bus_scan_epoch = self.scan_epoch;
        s.tick_profile = self.profile;
        s.q_target = self.q_target;
        s.qd_target = self.qd_target;
        self.fk.tcp(&self.q, &mut s.tcp);
        self.fk.tcp(&self.mirror.q, &mut s.tcp_commanded);
        self.fk.tcp(&self.q_target, &mut s.tcp_target);
        s.gravity_torque_nm = self.g;
        for i in 0..MAX_JOINTS {
            s.nodes[i] = self.bus_state.nodes[usize::from(self.node_of[i])];
            s.node_freshness[i] = self.bus.freshness(self.node_of[i]);
        }
        s.nodes[MAX_JOINTS] = self.bus_state.nodes[usize::from(self.gripper_node)];
        s.node_freshness[MAX_JOINTS] = self.bus.freshness(self.gripper_node);
        s.gripper = self.bus_state.gripper;
        s.tool = self.gripper_settle.status();
        s.homing = self.homing.status();
        s.errors = *self.errors.list();
        s.error_active = self.errors.any_hard();
        s.loop_stats = self.timing.stats();
        s.loop_stats.rt_fifo = self.rt_fifo;
        s.loop_stats.rt_pinned = self.rt_pinned;
        s.loop_stats.can_frame_age_max_ticks = self.bus_state.frame_age_max_ticks;
        s.loop_stats.can_frame_age_min_ticks = self.bus_state.frame_age_min_ticks;
        s.loop_stats.bus_tx_failures = self.bus_tx_failures;
        s.loop_stats.bus_rx_failures = self.bus_rx_failures;
        s.loop_stats.config_resend_failures = self.config_resend_failures;
        s.settle_residual_rad = self.settle_residual_rad;
        s.link = self.bus.link_health();
        s.exec = self.exec.status();
        s.jog = JogStatus {
            active: self.jog_joints != 0,
            joints: self.jog_joints,
            blocked_mask: self.jog_blocked,
        };
        s.io_lines = self.io_lines;
        s.io_inputs = self.n_io_inputs as u8;
        s.io_outputs = self.n_io_outputs as u8;
        s.stream = StreamStatus {
            substate: if self.mode == Mode::Stream {
                StreamSubstate::ControlActive
            } else {
                StreamSubstate::Unpaired
            },
            success_rate: self.stream_success,
            discard_pct: self.stream_discard,
        };
        self.writer.publish(&self.snap);
    }
}
