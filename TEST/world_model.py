import time


class LogBelief:
    def __init__(self, log_id):
        self.log_id = log_id
        self.p1 = None
        self.p2 = None
        self.normal = None
        self.last_seen = None

    @property
    def midpoint(self):
        return None if self.p1 is None or self.p2 is None else (self.p1 + self.p2) / 2.0

    def age(self):
        return None if self.last_seen is None else time.monotonic() - self.last_seen

    def is_fresh(self, max_age_s):
        age = self.age()
        return age is not None and age <= max_age_s


class WorldModel:
    def __init__(self, log_ids):
        self.logs = {log_id: LogBelief(log_id) for log_id in log_ids}

    def update(self, log_id, p1, p2, normal):
        belief = self.logs[log_id]
        belief.p1, belief.p2, belief.normal = p1, p2, normal
        belief.last_seen = time.monotonic()

    def get(self, log_id, max_age_s=None):
        belief = self.logs.get(log_id)
        if belief is None or belief.last_seen is None:
            return None
        if max_age_s is not None and not belief.is_fresh(max_age_s):
            return None
        return belief
