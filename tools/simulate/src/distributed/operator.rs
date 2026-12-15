//! Only simulator commands use this lease. ROS-Z writes remain available to
//! all trusted clients of the match router.
use super::connections::Viewer;
use color_eyre::eyre::{Result, ensure};
use simulator_protocol::{Command, Outcome, Request};
use std::{
    collections::VecDeque,
    time::{Duration, Instant},
};

const LEASE_TIMEOUT: Duration = Duration::from_secs(3);
const HISTORY: usize = 4096;

#[derive(Default)]
pub(super) struct Operator {
    owner: Option<(Viewer, Instant)>,
    cache: VecDeque<(String, Vec<u8>, Outcome)>,
}

impl Operator {
    pub fn client(&self) -> Option<String> {
        self.owner.as_ref().map(|(owner, _)| owner.client.clone())
    }
    pub fn owns(&self, viewer: &Viewer) -> bool {
        self.owner
            .as_ref()
            .is_some_and(|(owner, _)| owner == viewer)
    }
    pub fn renew(&mut self, viewer: &Viewer) {
        if let Some((owner, time)) = &mut self.owner
            && owner == viewer
        {
            *time = Instant::now();
        }
    }
    pub fn expired(&self) -> bool {
        self.owner
            .as_ref()
            .is_some_and(|(_, time)| time.elapsed() >= LEASE_TIMEOUT)
    }
    pub fn release(&mut self) {
        self.owner = None;
    }
    pub fn authorize(&mut self, viewer: &Viewer, command: &Command) -> Result<()> {
        if matches!(command, Command::Acquire) {
            ensure!(
                self.owner.is_none() || self.owns(viewer),
                "Another viewer owns the controls"
            );
            self.owner = Some((viewer.clone(), Instant::now()));
        }
        ensure!(self.owns(viewer), "Operator lease required");
        Ok(())
    }
    pub fn lookup(&self, viewer: &Viewer, id: &str, request: &Request) -> Result<Option<Outcome>> {
        let Some((_, bytes, outcome)) = self
            .cache
            .iter()
            .rev()
            .find(|(client, _, entry)| client == &viewer.client && entry.request == id)
        else {
            return Ok(None);
        };
        ensure!(
            bytes == &serde_json::to_vec(request)?,
            "Request ID was reused with different arguments"
        );
        Ok(Some(outcome.clone()))
    }
    pub fn remember(&mut self, viewer: &Viewer, request: &Request, outcome: Outcome) {
        if self.cache.len() == HISTORY {
            self.cache.pop_front();
        }
        self.cache.push_back((
            viewer.client.clone(),
            serde_json::to_vec(request).expect("decoded command"),
            outcome,
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use uuid::Uuid;
    #[test]
    fn one_operator_and_exact_retries_across_connections() {
        let a = Viewer {
            client: "a".into(),
            link: Uuid::new_v4(),
        };
        let b = Viewer {
            client: "b".into(),
            link: Uuid::new_v4(),
        };
        let mut op = Operator::default();
        op.authorize(&a, &Command::Acquire).unwrap();
        assert!(op.authorize(&b, &Command::Stop).is_err());
        assert!(op.authorize(&b, &Command::Acquire).is_err());
        let request = Request::Apply {
            session: "s".into(),
            request: "1".into(),
            revision: None,
            command: Command::Whistle,
        };
        op.remember(
            &a,
            &request,
            Outcome {
                request: "1".into(),
                tick: 7,
                revision: 0,
                error: None,
            },
        );
        op.release();
        let reconnect = Viewer {
            client: a.client,
            link: Uuid::new_v4(),
        };
        assert_eq!(
            op.lookup(&reconnect, "1", &request).unwrap().unwrap().tick,
            7
        );
        assert!(op.lookup(&reconnect, "1", &Request::Poll).is_err());
        assert!(op.lookup(&b, "1", &request).unwrap().is_none());
        assert!(op.authorize(&reconnect, &Command::Resume).is_err());
    }
}
