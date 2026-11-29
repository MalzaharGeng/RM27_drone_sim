"""Keep exposure-timed velocity histories separate for surveyed Tag cameras."""
import sys
from pathlib import Path

exp=Path(__file__).resolve().parents[1]
p=exp/"tag_bootstrap/localize.py"
code=p.read_text()

def swap(old,new):
    global code
    assert code.count(old)==1
    code=code.replace(old,new)

swap("        self.history = deque()","        self.history = {}")
swap("""            if old_key!=key or dt>.22:
                self.history.clear()
        self.history.append((t,p))
        while self.history and t-self.history[0][0]>420_000:
            self.history.popleft()
        v=None
        if len(self.history)>=3 and t-self.history[0][0]>=140_000:
            x=np.array([(stamp-t)*1e-6 for stamp,_ in self.history])
            x-=x.mean()
            v=(x @ np.asarray([pose for _,pose in self.history]))/float(x@x)
""","""        history=self.history.setdefault(key,deque())
        if history and t-history[-1][0]>220_000:
            history.clear()
        history.append((t,p))
        while history and t-history[0][0]>270_000:
            history.popleft()
        v=None
        if len(history)>=3 and t-history[0][0]>=140_000:
            x=np.array([(stamp-t)*1e-6 for stamp,_ in history])
            x-=x.mean()
            v=(x @ np.asarray([pose for _,pose in history]))/float(x@x)
""")
swap("        data=dict(exposure_us=t,rx_mono_us=rx,camera=key",
"""        with self.lock:
            near = min(self.clock,key=lambda p:abs(p[0]-t),default=None)
        capture_wall_us = near[1]+t-near[0] if near and abs(near[0]-t)<=8000 else None
        data=dict(capture_wall_us=capture_wall_us,exposure_us=t,rx_mono_us=rx,camera=key""")
if __name__=="__main__":
    sys.path.insert(0,str(p.parent))
    exec(compile(code,str(p),"exec"),{"__name__":"__main__","__file__":str(p)})
