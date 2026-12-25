//! Whether the running navigation is kept, restarted, or restarted later.

/// What to do with the running navigation for the config and rig wanted now.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    Keep,
    /// Restart it once the vehicle is disarmed.
    Wait,
    Restart,
}

/// `changed`: the config or the rig is another than the run started with;
/// `armed`: as the autopilot's heartbeat says, `None` without one.
pub fn next_step(changed: bool, armed: Option<bool>) -> Step {
    match (changed, armed) {
        (false, _) => Step::Keep,
        (true, Some(true)) => Step::Wait,
        (true, _) => Step::Restart,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_changed_config_restarts_the_run_only_while_disarmed() {
        assert_eq!(next_step(true, Some(true)), Step::Wait);
        assert_eq!(next_step(true, Some(false)), Step::Restart);
        // No flight controller (a Visor).
        assert_eq!(next_step(true, None), Step::Restart);
        for armed in [Some(true), Some(false), None] {
            assert_eq!(next_step(false, armed), Step::Keep);
        }
    }
}
