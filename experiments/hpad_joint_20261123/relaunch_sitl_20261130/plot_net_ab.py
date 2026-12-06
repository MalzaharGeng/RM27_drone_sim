"""Plot paired fixed-pose feature support and drift in physical units."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    fig, panels=plt.subplots(1,3,figsize=(13.8,4.1),layout="constrained")
    for entry,label,color,style in (
        ("net","Net","#345a9a","-"),("net_repeat","Net repeat","#6292c9","--"),
        ("hidden","Net hidden","#b24c33","-"),
    ):
        d=np.genfromtxt(a.run/entry/"drift.csv",delimiter=",",names=True,dtype=None,encoding="utf-8")
        s=np.genfromtxt(a.run/entry/"frames.csv",delimiter=",",names=True,dtype=None,encoding="utf-8")
        t=d["elapsed_s"]
        valid=d["valid_same_epoch"]
        ground=s["phase"]=="ground"
        for ax, values in zip(panels,(s["tracking_inliers"][ground],100*d["up_m"],100*d["horizontal_m"])):
            ax.plot(t,np.where(valid,values,np.nan),style,color=color,lw=1.55,label=label)
    for ax,y,title in zip(panels,("Count","Centimeters","Centimeters"),
                          ("Actual ORB-SLAM3 inliers","Vertical displacement","Horizontal displacement")):
        ax.set(title=title,xlabel="Seconds at the fixed ground pose",ylabel=y,xlim=(0,60))
        ax.grid(alpha=.22)
    panels[0].legend(frameon=False)
    fig.savefig(a.output,dpi=170)


if __name__=="__main__":
    main()
