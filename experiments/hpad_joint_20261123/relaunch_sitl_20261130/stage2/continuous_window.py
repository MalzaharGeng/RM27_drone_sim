"""Ground pose qualification on sensor timestamps, not the polling cadence."""
from collections import deque


class GroundWindow:
    def __init__(self,max_gap_us=190_000):
        self.max_gap_us=max_gap_us
        self.samples=deque()
        self.last=None

    def update(self, stamp, *, valid, contrary, boundary):
        # Missing topics on one poll are not contradictory. A time gap in
        # actual qualifying observations still breaks continuity.
        if contrary:
            self.samples.clear()
        if not valid or stamp is None or stamp<=boundary or (self.last is not None and stamp<=self.last):
            return False
        if self.samples and stamp-self.samples[-1]>self.max_gap_us:
            self.samples.clear()
        self.last=stamp
        self.samples.append(stamp)
        while len(self.samples)>1 and stamp-self.samples[1]>=1_600_000:
            self.samples.popleft()
        return (len(self.samples)>=18 and stamp-self.samples[0]>=1_500_000)
