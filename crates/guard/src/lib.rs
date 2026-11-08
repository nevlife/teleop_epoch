//! The vehicle's gate for remote motion commands.
//!
//! Commands are accepted only while armed, for the armed session and epoch, in increasing
//! sequence, inside their validity window and with finite values. Arming needs an epoch greater
//! than every epoch armed before, and a watchdog trip disarms until a new epoch arrives, so a
//! command that a network queue releases late can never move the vehicle again.

use std::time::Duration;

/// Wall-clock time in nanoseconds since the Unix epoch, as the operator stamps commands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct UnixNs(pub i64);

/// Monotonic time in nanoseconds, for the watchdog; never compared with [`UnixNs`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct SteadyNs(pub i64);

/// Longest validity a command may claim.
pub const MAX_VALID_FOR: Duration = Duration::from_secs(1);

#[derive(Clone, Debug)]
pub struct MotionCommand {
    pub robot_id: String,
    pub session_id: String,
    pub session_epoch: u64,
    pub sequence: u64,
    pub sent: UnixNs,
    pub valid_for: Duration,
    pub linear_mps: f64,
    pub angular_rps: f64,
    pub deadman: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motion {
    pub linear_mps: f64,
    pub angular_rps: f64,
    pub deadman: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reject {
    NotArmed,
    WrongSession,
    OldSequence,
    Expired,
    FutureTimestamp,
    InvalidValue,
}

/// Why the guard is not armed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum StopReason {
    NotArmed,
    Watchdog,
    /// Set by the caller: a remote stop, the peer leaving, a local emergency stop.
    External(String),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ArmError {
    EmptySession,
    /// The epoch does not exceed the last armed one.
    StaleEpoch {
        last: u64,
    },
}

pub struct Guard {
    robot_id: String,
    watchdog: Duration,
    future_skew: Duration,
    session_id: String,
    epoch: u64,
    last_sequence: Option<u64>,
    last_command: SteadyNs,
    stop: Option<StopReason>,
}

impl Guard {
    pub fn new(robot_id: impl Into<String>, watchdog: Duration, future_skew: Duration) -> Self {
        Self {
            robot_id: robot_id.into(),
            watchdog,
            future_skew,
            session_id: String::new(),
            epoch: 0,
            last_sequence: None,
            last_command: SteadyNs(0),
            stop: Some(StopReason::NotArmed),
        }
    }

    pub fn arm(&mut self, session_id: &str, epoch: u64, now: SteadyNs) -> Result<(), ArmError> {
        if session_id.is_empty() {
            return Err(ArmError::EmptySession);
        }
        if epoch <= self.epoch {
            return Err(ArmError::StaleEpoch { last: self.epoch });
        }
        session_id.clone_into(&mut self.session_id);
        self.epoch = epoch;
        self.last_sequence = None;
        self.last_command = now;
        self.stop = None;
        Ok(())
    }

    pub fn disarm(&mut self, reason: StopReason) {
        self.stop = Some(reason);
    }

    pub fn armed(&self) -> bool {
        self.stop.is_none()
    }

    pub fn epoch(&self) -> u64 {
        self.epoch
    }

    pub fn stop_reason(&self) -> Option<&StopReason> {
        self.stop.as_ref()
    }

    pub fn accept(
        &mut self,
        cmd: &MotionCommand,
        now: UnixNs,
        now_steady: SteadyNs,
    ) -> Result<Motion, Reject> {
        if !self.armed() {
            return Err(Reject::NotArmed);
        }
        if cmd.robot_id != self.robot_id
            || cmd.session_id != self.session_id
            || cmd.session_epoch != self.epoch
        {
            return Err(Reject::WrongSession);
        }
        if self.last_sequence.is_some_and(|last| cmd.sequence <= last) {
            return Err(Reject::OldSequence);
        }
        if cmd.valid_for.is_zero()
            || cmd.valid_for > MAX_VALID_FOR
            || !cmd.linear_mps.is_finite()
            || !cmd.angular_rps.is_finite()
        {
            return Err(Reject::InvalidValue);
        }
        if cmd.sent.0 > now.0.saturating_add(nanos(self.future_skew)) {
            return Err(Reject::FutureTimestamp);
        }
        if now.0.saturating_sub(cmd.sent.0) > nanos(cmd.valid_for) {
            return Err(Reject::Expired);
        }
        self.last_sequence = Some(cmd.sequence);
        self.last_command = now_steady;
        // Releasing the dead-man switch is a valid command to stand still.
        let (linear, angular) = if cmd.deadman {
            (cmd.linear_mps, cmd.angular_rps)
        } else {
            (0.0, 0.0)
        };
        Ok(Motion {
            linear_mps: linear,
            angular_rps: angular,
            deadman: cmd.deadman,
        })
    }

    /// Disarms when no command was accepted for longer than the watchdog; true on that trip.
    pub fn poll_watchdog(&mut self, now: SteadyNs) -> bool {
        if !self.armed() || now.0.saturating_sub(self.last_command.0) <= nanos(self.watchdog) {
            return false;
        }
        self.disarm(StopReason::Watchdog);
        true
    }
}

fn nanos(d: Duration) -> i64 {
    i64::try_from(d.as_nanos()).unwrap_or(i64::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: i64 = 1_000_000;

    fn guard() -> Guard {
        Guard::new(
            "rover-01",
            Duration::from_millis(250),
            Duration::from_millis(50),
        )
    }

    fn command(sequence: u64, sent_ms: i64) -> MotionCommand {
        MotionCommand {
            robot_id: "rover-01".into(),
            session_id: "session-a".into(),
            session_epoch: 10,
            sequence,
            sent: UnixNs(sent_ms * MS),
            valid_for: Duration::from_millis(200),
            linear_mps: 0.5,
            angular_rps: 0.2,
            deadman: true,
        }
    }

    #[test]
    fn requires_increasing_epoch_and_sequence() {
        let mut g = guard();
        assert_eq!(g.arm("session-a", 10, SteadyNs(0)), Ok(()));
        assert_eq!(
            g.arm("session-b", 10, SteadyNs(0)),
            Err(ArmError::StaleEpoch { last: 10 })
        );
        assert!(
            g.accept(&command(0, 1000), UnixNs(1100 * MS), SteadyNs(100))
                .is_ok()
        );
        assert_eq!(
            g.accept(&command(0, 1100), UnixNs(1100 * MS), SteadyNs(110)),
            Err(Reject::OldSequence)
        );
    }

    #[test]
    fn rejects_expired_future_and_invalid_commands() {
        let mut g = guard();
        g.arm("session-a", 10, SteadyNs(0)).unwrap();
        assert_eq!(
            g.accept(&command(1, 1000), UnixNs(1300 * MS), SteadyNs(10)),
            Err(Reject::Expired)
        );
        assert_eq!(
            g.accept(&command(2, 1400), UnixNs(1300 * MS), SteadyNs(20)),
            Err(Reject::FutureTimestamp)
        );
        let mut nan = command(3, 1300);
        nan.linear_mps = f64::NAN;
        assert_eq!(
            g.accept(&nan, UnixNs(1300 * MS), SteadyNs(30)),
            Err(Reject::InvalidValue)
        );
        let mut long = command(4, 1300);
        long.valid_for = Duration::from_millis(1500);
        assert_eq!(
            g.accept(&long, UnixNs(1300 * MS), SteadyNs(40)),
            Err(Reject::InvalidValue)
        );
    }

    #[test]
    fn other_sessions_are_refused() {
        let mut g = guard();
        g.arm("session-a", 10, SteadyNs(0)).unwrap();
        let mut other = command(1, 1000);
        other.session_epoch = 9;
        assert_eq!(
            g.accept(&other, UnixNs(1000 * MS), SteadyNs(1)),
            Err(Reject::WrongSession)
        );
        other = command(1, 1000);
        other.robot_id = "rover-02".into();
        assert_eq!(
            g.accept(&other, UnixNs(1000 * MS), SteadyNs(1)),
            Err(Reject::WrongSession)
        );
    }

    #[test]
    fn watchdog_latches_until_a_new_epoch() {
        let mut g = guard();
        g.arm("session-a", 10, SteadyNs(0)).unwrap();
        assert!(
            g.accept(&command(1, 1000), UnixNs(1000 * MS), SteadyNs(10))
                .is_ok()
        );
        assert!(!g.poll_watchdog(SteadyNs(250 * MS + 10)));
        assert!(g.poll_watchdog(SteadyNs(260 * MS + 11)));
        assert_eq!(g.stop_reason(), Some(&StopReason::Watchdog));
        assert_eq!(
            g.accept(&command(2, 1000), UnixNs(1000 * MS), SteadyNs(270 * MS)),
            Err(Reject::NotArmed)
        );
        assert!(g.arm("session-a", 10, SteadyNs(270 * MS)).is_err());
        assert!(g.arm("session-b", 11, SteadyNs(270 * MS)).is_ok());
    }

    #[test]
    fn released_deadman_commands_a_stop() {
        let mut g = guard();
        g.arm("session-a", 10, SteadyNs(0)).unwrap();
        let mut cmd = command(1, 1000);
        cmd.deadman = false;
        let motion = g.accept(&cmd, UnixNs(1000 * MS), SteadyNs(1)).unwrap();
        assert!(motion.linear_mps == 0.0 && motion.angular_rps == 0.0 && !motion.deadman);
    }
}
