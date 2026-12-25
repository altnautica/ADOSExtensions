use super::*;
use crate::fc_nav::FcFlow;

const S: i64 = 1_000_000_000;

/// Armed, no GPS, its own optical flow live.
fn flying() -> FcNavSnapshot {
    FcNavSnapshot {
        armed: true,
        origin_seen: true,
        boot_epoch: 1,
        flow: Some(FcFlow {
            quality: 120,
            age_ns: S / 20,
        }),
        ..FcNavSnapshot::default()
    }
}

struct Bridge {
    c: SourceCommander,
    gate: RestartGate,
    params: BTreeMap<String, f32>,
    now: i64,
}

impl Bridge {
    /// Flying on the external-nav set, which the flight controller accepted.
    fn on_extnav(cfg: ExternalNavConfig) -> Self {
        let mut b = Self {
            c: SourceCommander::new(&cfg),
            gate: RestartGate::default(),
            params: BTreeMap::new(),
            now: 0,
        };
        let sent = b.run(4 * S, |_| flying());
        assert_eq!(sent, [cfg.extnav_set]);
        b.accept();
        b
    }

    /// 100 ms ticks for `ns`; the sets sent.
    fn run(&mut self, ns: i64, fc: impl Fn(i64) -> FcNavSnapshot) -> Vec<u8> {
        let end = self.now + ns;
        let mut sent = Vec::new();
        while self.now < end {
            let good = Some(ExtnavHealth::Good);
            let act = self
                .c
                .tick(self.now, good, &fc(self.now), &self.params, &self.gate);
            sent.extend(act.send);
            self.now += S / 10;
        }
        sent
    }

    /// One tick with the command accepted.
    fn accept(&mut self) {
        let fc = FcNavSnapshot {
            source_set_ack: Some(ACCEPTED),
            ..flying()
        };
        assert!(self.run(S / 10, |_| fc).is_empty());
    }
}

/// The restart waits for the flight controller's acknowledgement of the
/// fallback set, and nothing switches back meanwhile.
#[test]
fn a_restart_in_flight_waits_for_the_fallback_sets_ack() {
    let mut b = Bridge::on_extnav(ExternalNavConfig::default());
    b.gate.ask(Mode::ExternalNav);
    assert_eq!(b.run(S / 2, |_| flying()), [2]);
    assert_eq!(b.gate.get(), Gate::Asked, "not before the ack");
    b.accept();
    assert_eq!(b.gate.get(), Gate::Granted);
    assert!(b.run(10 * S, |_| flying()).is_empty(), "stays handed back");
}

/// Never acknowledged: refused after three tries, the external-nav set is
/// commanded again (the switch may have happened and its ack been lost), and
/// the bridge flies on.
#[test]
fn an_unacknowledged_hand_back_is_refused_and_undone() {
    let mut b = Bridge::on_extnav(ExternalNavConfig::default());
    b.gate.ask(Mode::ExternalNav);
    assert_eq!(b.run(31 * S / 10, |_| flying()), [2, 2, 2]);
    assert_eq!(b.gate.get(), Gate::Refused(Refusal::NoAck));
    assert_eq!(b.run(S / 2, |_| flying()), [1]);
    b.accept();
    assert_eq!(b.c.switch().active(), Some(1));
    assert_eq!(b.gate.refusal(), Some(Refusal::NoAck), "not asked again");
}

#[test]
fn a_restart_in_flight_without_a_usable_fallback_is_refused() {
    let no_flow = |_| FcNavSnapshot {
        flow: None,
        ..flying()
    };
    let mut b = Bridge::on_extnav(ExternalNavConfig::default());
    b.gate.ask(Mode::ExternalNav);
    assert!(b.run(5 * S, no_flow).is_empty(), "nothing is commanded");
    assert_eq!(b.gate.get(), Gate::Refused(Refusal::NoFallback));
    assert_eq!(b.c.switch().active(), Some(1));
}

/// A GPS fallback needs a fix worth flying on and an origin.
#[test]
fn a_gps_fallback_needs_an_accurate_fix_and_an_origin() {
    let cfg = ExternalNavConfig::default();
    let params = BTreeMap::from([("EK3_SRC2_POSXY".to_string(), 3.0)]);
    let gps = |h_acc: u32, origin_seen: bool| FcNavSnapshot {
        gps_fix: 3,
        gps_h_acc_mm: Some(h_acc),
        origin_seen,
        flow: None,
        ..flying()
    };
    assert!(fallback_usable(&cfg, &params, &gps(1_000, true)));
    assert!(!fallback_usable(&cfg, &params, &gps(8_000, true)));
    assert!(!fallback_usable(&cfg, &params, &gps(1_000, false)));
    // A fallback set that itself flies on external navigation is none.
    let extnav = BTreeMap::from([("EK3_SRC2_POSXY".to_string(), 6.0)]);
    assert!(!fallback_usable(&cfg, &extnav, &gps(1_000, true)));
}

/// On the fallback set already (the pose was lost), the restart goes ahead at
/// once; the config changed back in time, the pose takes over again.
#[test]
fn on_the_fallback_set_the_restart_is_granted_and_can_be_withdrawn() {
    let mut b = Bridge::on_extnav(ExternalNavConfig::default());
    b.gate.ask(Mode::ExternalNav);
    b.run(S / 2, |_| flying());
    b.accept();
    b.gate.ask(Mode::ExternalNav);
    assert!(b.run(S, |_| flying()).is_empty(), "already there");
    assert_eq!(b.gate.get(), Gate::Granted);
    b.gate.withdraw();
    assert_eq!(b.run(S / 2, |_| flying()), [1]);
}

#[test]
fn only_the_modes_the_ekf_flies_on_hold_a_restart() {
    let g = RestartGate::default();
    g.ask(Mode::Off);
    assert_eq!(g.get(), Gate::Granted);
    g.ask(Mode::OpticalFlow);
    assert_eq!(g.refusal(), Some(Refusal::FlowInUse));
    for r in [Refusal::NoFallback, Refusal::NoAck, Refusal::FlowInUse] {
        assert!(r.as_str().starts_with(REFUSED_PREFIX));
    }
}

/// A command still being retried when the flight controller reboots is
/// dropped, not resent to the new boot.
#[test]
fn a_pending_source_set_does_not_outlive_its_boot() {
    let mut p = PendingSet::new(2, 3);
    let fc = |boot_epoch| FcNavSnapshot {
        boot_epoch,
        ..flying()
    };
    assert_eq!(p.step(0, &fc(3)), Progress::Send);
    assert_eq!(p.step(S / 2, &fc(3)), Progress::Waiting);
    assert_eq!(p.step(S, &fc(4)), Progress::Rebooted);
}

#[test]
fn the_position_is_on_gnss_only_on_a_gps_set() {
    let bench = ExternalNavConfig {
        gps_primary: true,
        extnav_set: 2,
        fallback_set: 1,
        ..ExternalNavConfig::default()
    };
    let none = BTreeMap::new();
    assert!(on_gnss(&bench, Some(1), &none, true));
    assert!(!on_gnss(&bench, Some(2), &none, true));
    assert!(on_gnss(&bench, None, &none, false), "the boot set");
    assert!(!on_gnss(&bench, None, &none, true), "started in flight");
    let flow = ExternalNavConfig::default();
    assert!(!on_gnss(&flow, Some(1), &none, true));
    assert!(!on_gnss(&flow, Some(2), &none, true));
    let gps2 = BTreeMap::from([("EK3_SRC2_POSXY".to_string(), 3.0)]);
    assert!(on_gnss(&flow, Some(2), &gps2, true));
}
