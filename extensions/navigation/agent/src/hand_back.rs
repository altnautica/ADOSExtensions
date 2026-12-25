//! Letting go of the EKF in flight.
//!
//! A disengage or any other config change restarts the process, and with it
//! the `ODOMETRY` the EKF may be flying on stops. Disarmed that is harmless.
//! Armed, the flight controller is first put on the fallback source set: the
//! config watcher asks ([`RestartGate::ask`]), the external-nav tick commands
//! the set and answers once the flight controller has acknowledged it
//! ([`SourceCommander`]), and only then does the process restart. Without a
//! fallback the EKF can fly on, or without the acknowledgement, the restart
//! is refused: the old config runs on until the vehicle is disarmed or the
//! config changes again. In the optical-flow modes there is no other set to
//! command, so a change waits for the disarm.

use std::collections::BTreeMap;
use std::sync::Mutex;

use crate::config::Mode;
use crate::external_nav::ExtnavHealth;
use crate::fc_nav::FcNavSnapshot;
use crate::nav_config::ExternalNavConfig;
use crate::source_set::{gps_usable, Fc, SourceSwitch};

/// `EK3_SRCn_POSXY` / `_VELXY` values.
const SRC_NONE: i32 = 0;
const SRC_GPS: i32 = 3;
const SRC_FLOW: i32 = 5;
/// `MAV_RESULT_ACCEPTED`.
const ACCEPTED: u8 = 0;
const ACK_WAIT_NS: i64 = 1_000_000_000;
const MAX_COMMAND_TRIES: u8 = 3;
/// The flight controller's flow must be this fresh to fall back on it.
const FLOW_FRESH_NS: i64 = 1_000_000_000;

/// Why a restart in flight was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refusal {
    /// The fallback set has no source the EKF could fly on now.
    NoFallback,
    /// The flight controller did not accept the fallback set.
    NoAck,
    /// The EKF may be flying on this plugin's optical flow.
    FlowInUse,
}

impl Refusal {
    /// The `degradedReasons` key.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::NoFallback => "restart_refused_no_fallback",
            Self::NoAck => "restart_refused_no_ack",
            Self::FlowInUse => "restart_refused_flow_in_use",
        }
    }
}

/// Every [`Refusal::as_str`] starts with this.
pub const REFUSED_PREFIX: &str = "restart_refused_";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Gate {
    /// Nobody asks to restart.
    #[default]
    Idle,
    /// Asked; the fallback set is to be commanded.
    Asked,
    /// The flight controller is on the fallback set.
    Granted,
    Refused(Refusal),
}

/// Between the config watcher and the external-nav tick.
#[derive(Debug, Default)]
pub struct RestartGate(Mutex<Gate>);

impl RestartGate {
    pub fn get(&self) -> Gate {
        *self.0.lock().expect("restart gate lock")
    }

    fn set(&self, g: Gate) {
        *self.0.lock().expect("restart gate lock") = g;
    }

    /// Ask to restart in flight while running `mode`.
    pub fn ask(&self, mode: Mode) {
        self.set(match mode {
            Mode::Off => Gate::Granted,
            Mode::ExternalNav => Gate::Asked,
            Mode::OpticalFlow | Mode::OpticalFlowDegraded => Gate::Refused(Refusal::FlowInUse),
        });
    }

    /// The config is back to what the process runs.
    pub fn withdraw(&self) {
        self.set(Gate::Idle);
    }

    pub fn refusal(&self) -> Option<Refusal> {
        match self.get() {
            Gate::Refused(r) => Some(r),
            _ => None,
        }
    }
}

/// A source-set command waiting for its `COMMAND_ACK`.
#[derive(Debug)]
struct PendingSet {
    set: u8,
    sent_at: Option<i64>,
    tries: u8,
    /// The flight-controller boot it was meant for.
    boot_epoch: u64,
}

/// What became of a [`PendingSet`] this tick.
#[derive(Debug, PartialEq, Eq)]
enum Progress {
    Waiting,
    Send,
    Accepted,
    Failed,
    /// The flight controller rebooted: the command and its retries belong to
    /// the boot they were decided for.
    Rebooted,
}

impl PendingSet {
    fn new(set: u8, boot_epoch: u64) -> Self {
        Self {
            set,
            sent_at: None,
            tries: 0,
            boot_epoch,
        }
    }

    /// Sent up to [`MAX_COMMAND_TRIES`] times, [`ACK_WAIT_NS`] apart, until
    /// the flight controller accepts it.
    fn step(&mut self, now_ns: i64, fc: &FcNavSnapshot) -> Progress {
        if self.boot_epoch != fc.boot_epoch {
            return Progress::Rebooted;
        }
        if self.sent_at.is_some() && fc.source_set_ack == Some(ACCEPTED) {
            return Progress::Accepted;
        }
        if self.sent_at.is_some_and(|t| now_ns - t < ACK_WAIT_NS) {
            return Progress::Waiting;
        }
        if self.tries >= MAX_COMMAND_TRIES {
            return Progress::Failed;
        }
        self.tries += 1;
        self.sent_at = Some(now_ns);
        Progress::Send
    }
}

/// What the tick has to do for the source sets.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Act {
    /// A new command: forget the last acknowledgement first.
    pub clear_ack: bool,
    /// Send `MAV_CMD_SET_EKF_SOURCE_SET` with this set.
    pub send: Option<u8>,
}

/// The source-set machine with its command, its acknowledgement and the
/// restart gate.
pub struct SourceCommander {
    cfg: ExternalNavConfig,
    switch: SourceSwitch,
    pending: Option<PendingSet>,
    /// The set the flight controller last accepted, and its boot.
    confirmed: Option<(u8, u64)>,
    /// The set commanded before the fallback was for a restart; `None` while
    /// none is being handed back.
    handing_back: Option<Option<u8>>,
}

impl SourceCommander {
    pub fn new(cfg: &ExternalNavConfig) -> Self {
        Self {
            cfg: cfg.clone(),
            switch: SourceSwitch::new(cfg),
            pending: None,
            confirmed: None,
            handing_back: None,
        }
    }

    pub fn switch(&self) -> &SourceSwitch {
        &self.switch
    }

    fn command(&mut self, set: u8, fc: &FcNavSnapshot, act: &mut Act) {
        eprintln!("navigation: EKF source set -> {set}");
        self.pending = Some(PendingSet::new(set, fc.boot_epoch));
        act.clear_ack = true;
    }

    /// Advance one tick: `health` as [`SourceSwitch::update`] takes it,
    /// `params` the flight controller's parameters read so far.
    pub fn tick(
        &mut self,
        now_ns: i64,
        health: Option<ExtnavHealth>,
        fc: &FcNavSnapshot,
        params: &BTreeMap<String, f32>,
        gate: &RestartGate,
    ) -> Act {
        let mut act = Act::default();
        match gate.get() {
            Gate::Asked if self.pending.is_none() || self.handing_back.is_none() => {
                self.hand_back(fc, params, gate, &mut act)
            }
            Gate::Asked | Gate::Granted => {}
            Gate::Idle | Gate::Refused(_) => {
                self.handing_back = None;
                let gps_ok = gps_usable(fc.gps_fix, fc.gps_h_acc_mm);
                if let Some(set) = self.switch.update(now_ns, health, gps_ok, Fc::of(fc)) {
                    self.command(set, fc, &mut act);
                }
            }
        }
        let Some(p) = self.pending.as_mut() else {
            return act;
        };
        let set = p.set;
        match p.step(now_ns, fc) {
            Progress::Waiting => {}
            Progress::Send => act.send = Some(set),
            Progress::Accepted => {
                self.pending = None;
                self.confirmed = Some((set, fc.boot_epoch));
                if self.handing_back.is_some() {
                    gate.set(Gate::Granted);
                }
            }
            Progress::Failed => {
                eprintln!(
                    "navigation: EKF source set {set} not accepted (ack {:?})",
                    fc.source_set_ack
                );
                self.pending = None;
                if let Some(before) = self.handing_back.take() {
                    gate.set(Gate::Refused(Refusal::NoAck));
                    // It may have switched and only its answer been lost.
                    self.switch.set_active(before);
                    if let Some(set) = before {
                        self.command(set, fc, &mut act);
                    }
                }
            }
            Progress::Rebooted => {
                eprintln!(
                    "navigation: EKF source set command dropped: the flight controller rebooted"
                );
                self.pending = None;
                // It is on its boot set, and disarmed: nothing to hand back.
                if self.handing_back.is_some() {
                    gate.set(Gate::Granted);
                }
            }
        }
        act
    }

    /// Command the fallback set for a restart, or say why not.
    fn hand_back(
        &mut self,
        fc: &FcNavSnapshot,
        params: &BTreeMap<String, f32>,
        gate: &RestartGate,
        act: &mut Act,
    ) {
        let fallback = self.cfg.fallback_set;
        if self.switch.active() == Some(fallback)
            && self.confirmed == Some((fallback, fc.boot_epoch))
        {
            gate.set(Gate::Granted);
        } else if fallback_usable(&self.cfg, params, fc) {
            self.handing_back = Some(self.switch.active());
            self.switch.set_active(Some(fallback));
            self.command(fallback, fc, act);
        } else {
            eprintln!(
                "navigation: config changed in flight, but the EKF has no usable fallback source"
            );
            gate.set(Gate::Refused(Refusal::NoFallback));
        }
    }
}

fn param(params: &BTreeMap<String, f32>, set: u8, axis: &str) -> Option<i32> {
    params
        .get(&format!("EK3_SRC{set}_{axis}"))
        .map(|v| *v as i32)
}

/// Whether the EKF can fly on the fallback set now: a usable GPS and an EKF
/// origin for a GPS set, the flight controller's own optical flow for a flow
/// set. A set whose parameters are unread is taken for the one the config
/// implies.
fn fallback_usable(
    cfg: &ExternalNavConfig,
    params: &BTreeMap<String, f32>,
    fc: &FcNavSnapshot,
) -> bool {
    let implied = if cfg.gps_primary { SRC_GPS } else { SRC_NONE };
    match param(params, cfg.fallback_set, "POSXY").unwrap_or(implied) {
        SRC_GPS => gps_usable(fc.gps_fix, fc.gps_h_acc_mm) && fc.origin_seen,
        SRC_NONE => {
            param(params, cfg.fallback_set, "VELXY").unwrap_or(SRC_FLOW) == SRC_FLOW
                && fc
                    .flow
                    .is_some_and(|f| f.quality > 0 && f.age_ns <= FLOW_FRESH_NS)
        }
        _ => false,
    }
}

/// Whether the active source set takes its horizontal position from GNSS:
/// `active` as [`SourceSwitch::active`], the boot set 1 before any while
/// disarmed. A start in flight does not know the set, so it does not claim
/// GNSS.
pub fn on_gnss(
    cfg: &ExternalNavConfig,
    active: Option<u8>,
    params: &BTreeMap<String, f32>,
    armed: bool,
) -> bool {
    match active.or((!armed).then_some(1)) {
        Some(set) => param(params, set, "POSXY")
            .map_or(cfg.gps_primary && set == cfg.fallback_set, |v| v == SRC_GPS),
        None => false,
    }
}

#[cfg(test)]
#[path = "hand_back_tests.rs"]
mod tests;
