//! Who is connected for which robot, and the session each pair runs under.

use std::collections::HashMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Deserialize, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Role {
    Vehicle,
    Operator,
}

pub type PeerId = u64;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Session {
    pub id: String,
    pub epoch: u64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Pair {
    pub vehicle: PeerId,
    pub operator: PeerId,
    pub session: Session,
}

#[derive(Debug, PartialEq, Eq)]
pub enum JoinError {
    RoleTaken,
}

#[derive(Default)]
struct Slot {
    vehicle: Option<PeerId>,
    operator: Option<PeerId>,
    last_epoch: u64,
}

#[derive(Default)]
pub struct Registry {
    slots: HashMap<String, Slot>,
    robot_of: HashMap<PeerId, String>,
}

impl Registry {
    /// Adds the peer; returns the new pair once both roles are present.
    pub fn join(
        &mut self,
        robot_id: &str,
        role: Role,
        peer: PeerId,
        now_unix_ms: u64,
    ) -> Result<Option<Pair>, JoinError> {
        let slot = self.slots.entry(robot_id.to_owned()).or_default();
        let place = match role {
            Role::Vehicle => &mut slot.vehicle,
            Role::Operator => &mut slot.operator,
        };
        if place.is_some() {
            return Err(JoinError::RoleTaken);
        }
        *place = Some(peer);
        self.robot_of.insert(peer, robot_id.to_owned());
        let (Some(vehicle), Some(operator)) = (slot.vehicle, slot.operator) else {
            return Ok(None);
        };
        // The vehicle arms only for an epoch above every one it armed before. Wall-clock
        // milliseconds keep that true across server restarts; +1 keeps it true within one.
        slot.last_epoch = now_unix_ms.max(slot.last_epoch + 1);
        let session = Session {
            id: uuid::Uuid::new_v4().to_string(),
            epoch: slot.last_epoch,
        };
        Ok(Some(Pair {
            vehicle,
            operator,
            session,
        }))
    }

    /// Removes the peer; returns its counterpart, whose session has ended.
    pub fn leave(&mut self, peer: PeerId) -> Option<PeerId> {
        let robot_id = self.robot_of.remove(&peer)?;
        let slot = self.slots.get_mut(&robot_id)?;
        if slot.vehicle == Some(peer) {
            slot.vehicle = None;
            slot.operator
        } else {
            slot.operator = None;
            slot.vehicle
        }
    }

    pub fn counterpart(&self, peer: PeerId) -> Option<PeerId> {
        let slot = self.slots.get(self.robot_of.get(&peer)?)?;
        let other = if slot.vehicle == Some(peer) {
            slot.operator
        } else {
            slot.vehicle
        };
        other.filter(|_| slot.vehicle.is_some() && slot.operator.is_some())
    }

    pub fn connected(&self) -> Vec<(String, bool, bool)> {
        let mut out: Vec<_> = self
            .slots
            .iter()
            .map(|(id, s)| (id.clone(), s.vehicle.is_some(), s.operator.is_some()))
            .collect();
        out.sort();
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pairs_once_both_roles_join() {
        let mut r = Registry::default();
        assert_eq!(r.join("rover-01", Role::Vehicle, 1, 1000), Ok(None));
        let pair = r
            .join("rover-01", Role::Operator, 2, 1000)
            .unwrap()
            .unwrap();
        assert_eq!(
            (pair.vehicle, pair.operator, pair.session.epoch),
            (1, 2, 1000)
        );
        assert_eq!(r.counterpart(1), Some(2));
        assert_eq!(
            r.join("rover-01", Role::Operator, 3, 1000),
            Err(JoinError::RoleTaken)
        );
    }

    #[test]
    fn epochs_increase_even_when_the_clock_does_not() {
        let mut r = Registry::default();
        r.join("rover-01", Role::Vehicle, 1, 5000).unwrap();
        let first = r
            .join("rover-01", Role::Operator, 2, 5000)
            .unwrap()
            .unwrap();
        assert_eq!(r.leave(2), Some(1));
        assert_eq!(r.counterpart(1), None);
        // The clock stepped back; the epoch still grows.
        let second = r
            .join("rover-01", Role::Operator, 3, 4000)
            .unwrap()
            .unwrap();
        assert!(second.session.epoch > first.session.epoch);
        assert_ne!(second.session.id, first.session.id);
    }

    #[test]
    fn robots_are_separate() {
        let mut r = Registry::default();
        r.join("rover-01", Role::Vehicle, 1, 0).unwrap();
        assert_eq!(r.join("rover-02", Role::Operator, 2, 0), Ok(None));
        assert_eq!(r.counterpart(1), None);
    }
}
