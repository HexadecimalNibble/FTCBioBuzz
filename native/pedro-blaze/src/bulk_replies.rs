use std::time::{Duration, Instant};

pub(crate) const REPLY_TIMEOUT: Duration = Duration::from_millis(24);

pub(crate) struct BulkReplies {
    pending: [Option<(u8, Instant)>; 2],
    last_accepted: Option<Instant>,
    last_issued: Option<Instant>,
    pub(crate) timeouts: u64,
    pub(crate) ignored: u64,
}

impl BulkReplies {
    pub(crate) const fn new() -> Self {
        Self { pending: [None; 2], last_accepted: None, last_issued: None, timeouts: 0, ignored: 0 }
    }

    pub(crate) fn expire(&mut self, now: Instant) {
        for slot in &mut self.pending {
            if slot.is_some_and(|(_, sent)| now.saturating_duration_since(sent) >= REPLY_TIMEOUT) {
                *slot = None;
                self.timeouts += 1;
            }
        }
    }

    pub(crate) fn has_room(&self, depth: usize) -> bool {
        self.pending[..depth].contains(&None)
    }

    pub(crate) fn may_issue(&self, now: Instant, depth: usize, interval: Duration) -> bool {
        self.has_room(depth) && self.last_issued.is_none_or(|last| now.saturating_duration_since(last) >= interval)
    }

    pub(crate) fn push(&mut self, id: u8, now: Instant) {
        self.last_issued = Some(now);
        let slot = self.pending.iter_mut().find(|slot| slot.is_none()).expect("available bulk slot");
        *slot = Some((id, now));
    }

    pub(crate) fn take(&mut self, id: u8, now: Instant) -> Option<Duration> {
        self.expire(now);
        let Some(slot) = self.pending.iter_mut().find(|slot| slot.is_some_and(|(ref_id, sent)| ref_id == id && now >= sent)) else {
            self.ignored += 1;
            return None;
        };
        let (_, sent) = slot.take().expect("matching bulk slot");
        if self.last_accepted.is_some_and(|last| sent <= last) {
            self.ignored += 1;
            return None;
        }
        self.last_accepted = Some(sent);
        Some(now.saturating_duration_since(sent))
    }

    pub(crate) fn clear(&mut self) {
        self.pending.fill(None);
        self.last_accepted = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accepts_only_matching_requests_at_configured_depth() {
        let now = Instant::now();
        let mut replies = BulkReplies::new();
        replies.push(255, now);
        assert!(!replies.has_room(1));
        assert!(replies.has_room(2));
        replies.push(1, now + Duration::from_millis(1));
        assert!(!replies.has_room(2));
        assert_eq!(replies.take(1, now), None);
        let arrival = now + Duration::from_millis(2);
        assert_eq!(replies.take(28, arrival), None);
        assert_eq!(replies.take(1, arrival), Some(Duration::from_millis(1)));
        assert_eq!(replies.take(255, arrival), None);
        assert_eq!(replies.take(1, arrival), None);
        assert_eq!(replies.ignored, 4);
    }

    #[test]
    fn refill_respects_the_minimum_interval() {
        let now = Instant::now();
        let rate = Duration::from_millis(1);
        let mut replies = BulkReplies::new();
        assert!(replies.may_issue(now, 2, rate));
        replies.push(1, now);
        assert!(!replies.may_issue(now + Duration::from_micros(999), 2, rate));
        assert!(replies.may_issue(now + rate, 2, rate));
        replies.push(2, now + rate);
        assert!(!replies.may_issue(now + rate * 2, 2, rate));
    }

    #[test]
    fn expires_slots_and_clears_on_neutral_or_stop() {
        let now = Instant::now();
        let mut replies = BulkReplies::new();
        replies.push(1, now);
        let expired = now + REPLY_TIMEOUT;
        assert_eq!(replies.take(1, expired), None);
        assert_eq!(replies.timeouts, 1);
        replies.push(2, expired);
        replies.clear();
        assert_eq!(replies.take(2, expired), None);
        assert!(replies.has_room(1));
    }
}
