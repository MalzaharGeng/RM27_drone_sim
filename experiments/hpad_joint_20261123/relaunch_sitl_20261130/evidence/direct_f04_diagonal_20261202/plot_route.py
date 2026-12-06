"""Plot the planned f04 corridor and the opt01 truth track side by side."""
import csv
import json
import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.patches import Circle
import numpy as np

here=Path(__file__).resolve().parent
run=here.parent/"direct_f04_outbound_20261202_opt01"
plan=json.loads((here/"route.json").read_text())
diag=json.loads((run/"first_failure_diagnosis.json").read_text())
with (run/"truth.csv").open() as f:
    truth=np.array([[int(row["sim_us"])/1e6, *(float(row[k]) for k in "xyz")] for row in csv.DictReader(f)])
with (run/"excitation_timing.json").open() as f:
    timing=json.load(f)
path=np.array([plan["start_center_enu"],*[p["enu"] for p in plan["ordered_mission"]]])
plate=np.array(plan["plate_center_enu"])
retreat=np.array(plan["landing_hover_enu"])
ground=plan["landing_body_z_m"]
terrain=np.load(here/"terrain.npz")
xes,ys,heights=(terrain[k] for k in ("x","y","height"))
start=timing["climb_sim_s"]
cutoff=diag["guard"]["sim_s"]
active=truth[(truth[:,0]>=start)&(truth[:,0]<=cutoff),1:]
protect=truth[truth[:,0]>=cutoff,1:]
takeoff=truth[np.argmin(abs(truth[:,0]-start)),1:]
withdraw=truth[np.argmin(abs(truth[:,0]-cutoff)),1:]
final=protect[-1]
finger=truth[np.argmin(abs(truth[:,0]-timing["viba2_received_sim_s"])),1:]
blue, orange, red, green, ink, quiet="#205ED4","#A44808","#A92D43","#00726B","#152340","#53647B"
font_manager.fontManager.addfont("/mnt/c/Windows/Fonts/msyh.ttc")
plt.rcParams.update({"font.family":"Microsoft YaHei","axes.unicode_minus":False,"font.size":11,
                     "text.color":ink,"axes.labelcolor":quiet,"xtick.color":quiet,"ytick.color":quiet,
                     "axes.edgecolor":"#D9E1ED","figure.facecolor":"#F6F8FC","axes.facecolor":"white",
                     "savefig.facecolor":"#F6F8FC","svg.fonttype":"path"})

fig=plt.figure(figsize=(13.2,10.6),dpi=150)
fig.text(.077,.958,"RM27 f04 低空去程路线",fontsize=29,color=ink,weight="bold")
fig.text(.078,.916,"H 台南侧绕出，再斜飞到基地板前  /  opt01 · 优化版单轮仿真",fontsize=13,color=quiet)

def setup(ax,title,xlabel,ylabel):
    ax.set_title(title,loc="left",fontsize=14,weight="bold",pad=9)
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.spines[["top","right"]].set_visible(False)
    ax.tick_params(length=0,pad=5)
    ax.set_axisbelow(True)
    ax.grid(color="#E6ECF3",linewidth=.7,zorder=0)

def groundmap(ax,opacity=.57):
    levels=[.02,.40,.80,1.50,2.60,5.]
    ax.contourf(xes,ys,heights.T,levels=levels,
                colors=["#F4F7FA","#E0E7EF","#C2CDDE","#9CAEC8","#74869E"],
                alpha=opacity,zorder=1)
    ax.contour(xes,ys,heights.T,levels=[1.50,2.60],colors=["#A3B3C8","#8495AF"],
               linewidths=.55,alpha=.55,zorder=2)

def hold_area(ax):
    radius=math.sqrt(plan["board_distance_max_m"]**2-(path[-1,2]-plate[2])**2)
    ax.add_patch(Circle(plate[:2],radius,fc="#DBF2E9",ec=green,lw=1.15,ls=(0,(4,3)),alpha=.70,zorder=3))

def line2(ax,coords,color,ls="-",lw=2.35,**kw):
    ax.plot(coords[:,0],coords[:,1],color=color,ls=ls,lw=lw,solid_capstyle="round",**kw)

def point(ax,p,color,mark="o",size=48,**kw):
    ax.scatter(*p[:2],s=size,marker=mark,c=color,edgecolors="white",linewidths=1.1,zorder=9,**kw)

def label(ax,text,p,offset,color=ink,align="left"):
    ax.annotate(text,xy=p[:2],xytext=offset,textcoords="offset points",ha=align,color=color,
                va="center",fontsize=10,zorder=12,arrowprops=dict(arrowstyle="-",color=color,lw=.8,
                shrinkA=4,shrinkB=5),bbox=dict(facecolor="white",edgecolor="none",alpha=.9,pad=2.))

def arrow(ax,a,b,color):
    ax.annotate("",xy=b[:2],xytext=a[:2],arrowprops=dict(arrowstyle="-|>",mutation_scale=14,color=color,lw=1.6),
                zorder=8)

ax=fig.add_axes([.08,.635,.87,.234])
setup(ax,"01   赛场俯视 · 场地 ENU","东向 E（米）","北向 N（米）")
groundmap(ax)
hold_area(ax)
line2(ax,path,blue,ls=(0,(6,3)),zorder=5)
for a,b in zip(path[2:4],path[3:]):
    arrow(ax,a+.56*(b-a),a+.61*(b-a),blue)
line2(ax,active,orange,lw=2.6,zorder=6)
line2(ax,protect,red,ls=":",lw=2.6,zorder=6)
ax.scatter(path[:,0],path[:,1],s=24,color=blue,zorder=6,edgecolors="white",linewidths=.65)
point(ax,plate,ink,"D",48)
label(ax,"H 台：实际飞行范围",takeoff,(16,36),orange)
label(ax,"经南侧开口",path[2],(25,-29),blue)
label(ax,"板前计划悬停",path[-1],(-80,21),green,align="center")
ax.text(14.7,8.38,"深灰表示较高的固定结构",color=quiet,fontsize=9.5,zorder=10)
ax.set(xlim=(12.7,26.25),ylim=(5.96,8.99),xticks=np.arange(13,27),yticks=[6,7,8,9])
ax.legend(handles=[
    Line2D([],[],color=blue,ls=(0,(6,3)),lw=2.6,label="计划路线（未实飞）"),
    Line2D([],[],color=orange,lw=2.6,label="实际自主飞行"),
    Line2D([],[],color=red,ls=":",lw=2.6,label="保护落地轨迹")],
    loc="lower center",bbox_to_anchor=(.59,0.025),ncol=3,frameon=True,facecolor="white",edgecolor="#E6ECF3",
    handlelength=2.7,fontsize=9.5)

ax=fig.add_axes([.08,.388,.87,.157])
setup(ax,"02   计划高度剖面 · 离场路线 12.30 米","沿计划航线的水平里程（米）","场地高度（米）")
distances=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1))]
ax.axhline(4.38,color="#97A3B8",lw=1.3,ls=(0,(4,4)))
ax.text(.18,4.49,"旧路线最高目标 4.38 米",color=quiet,fontsize=10)
ax.plot(distances,path[:,2],color=blue,ls=(0,(6,3)),lw=2.4,marker="o",ms=5,
        markeredgecolor="white",markeredgewidth=.8)
ax.text(.74,2.72,"最高目标 2.39 米",color=blue,fontsize=10)
ax.text(distances[-1]-.2,1.93,"板前悬停高度 1.60 米",ha="right",color=green,fontsize=10)
ax.set(xlim=(-.18,distances[-1]+.28),ylim=(1.1,4.89),xticks=np.arange(0,13,2),yticks=[1.5,2.5,3.5,4.5])

left=fig.add_axes([.08,.105,.40,.195])
setup(left,"03   H 台局部 · 实际轨迹","东向 E（米）","北向 N（米）")
groundmap(left,.29)
line2(left,path[:2],blue,ls=(0,(6,3)),zorder=3)
line2(left,active,orange,zorder=7)
line2(left,protect,red,ls=":",lw=2.7,zorder=7)
point(left,takeoff,orange,size=52)
point(left,finger,orange,"s",46)
point(left,withdraw,red,"X",71)
point(left,final,red,"o",47)
label(left,"起飞",takeoff,(27,15),orange)
label(left,"VIBA2 完成",finger,(-21,-25),orange,align="right")
label(left,"撤出 Offboard",withdraw,(18,-44),red)
label(left,"保护落地",final,(-13,27),red,align="right")
left.set(xlim=(12.94,13.30),ylim=(6.80,7.15),xticks=[13.,13.1,13.2,13.3],yticks=[6.8,6.9,7.,7.1])

right=fig.add_axes([.567,.105,.38,.195])
setup(right,"04   板前局部 · 计划悬停与降落","东向 E（米）","北向 N（米）")
groundmap(right,.29)
hold_area(right)
line2(right,path[-2:],blue,ls=(0,(6,3)),zorder=5)
line2(right,np.array([path[-1],retreat]),green,ls=":",lw=2.5,zorder=8)
arrow(right,path[-1]+.20*(retreat-path[-1]),path[-1]+.64*(retreat-path[-1]),green)
point(right,plate,ink,"D",57)
point(right,path[-1],green,"o",66)
point(right,retreat,green,"s",59)
label(right,"板中心",plate,(15,23),ink)
label(right,"停留 5 秒\n距板中心 0.564 米",path[-1],(8,-34),green)
label(right,"后退 0.48 米后下降",retreat,(-15,27),green,align="center")
right.text(25.04,8.73,"0.7 米范围（悬停高度切面）",color=green,fontsize=9)
right.set(xlim=(23.93,26.45),ylim=(7.32,8.90),xticks=[24,24.5,25,25.5,26],yticks=[7.5,8,8.5])

fig.text(.079,.028,"本轮未切至位置 Offboard；板前停留和计划降落均未执行。底图来自 f04 固定碰撞网格。",fontsize=10,color=quiet)
out=Path(sys.argv[1])
fig.savefig(out,dpi=180)
