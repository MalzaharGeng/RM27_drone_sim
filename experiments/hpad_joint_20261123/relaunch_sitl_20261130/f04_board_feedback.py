"""Fresh, bounded terminal observation correction; never rebase the H-pad frame."""
from collections import deque
import math
from statistics import median


class BoardFeedback:
    def __init__(self):
        self.samples=deque(maxlen=12)
        self.last=0
        self.offset=(0.,0.,0.)
        self.last_active=None

    def ingest(self, record, sim, now, epoch):
        if not (record and record.get("epoch")==epoch and record.get("result")):
            return False
        t=record["exposure_us"]
        if (type(t) is not int or t<=self.last or not -.025<=sim-t/1e6<=.20
                or not 0<=now-record["mono"]<=.24):
            return False
        drift=tuple(a-b for a,b in zip(record["result"]["enu"],record["prior_enu"]))
        if len(drift)!=3 or not all(map(math.isfinite,drift)) or math.hypot(*drift)>.23:
            return False
        self.samples.append((t,drift))
        self.last=t
        return True

    def correction(self,sim):
        if not -.025<=sim-self.last/1e6<=.20:
            return None
        active=[(t,p) for t,p in self.samples if self.last-t<=390_000]
        if len(active)<4 or active[-1][0]-active[0][0]<95_000:
            return None
        center=tuple(median(p[i] for _,p in active) for i in range(3))
        if max(math.dist(p,center) for _,p in active)>.047:
            return None
        return center

    def track(self,center,dt):
        change=tuple(x-y for x,y in zip(center,self.offset))
        size=math.hypot(*change)
        step=min(1.,.125*dt/size) if size else 1.
        self.offset=tuple(x+step*d for x,d in zip(self.offset,change))
        return math.dist(self.offset,center)<=.012
