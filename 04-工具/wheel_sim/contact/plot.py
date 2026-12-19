"""Generate the mixed-manoeuvre plots with the locally installed Chinese fonts."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pathlib import Path
folder=Path(__file__).resolve().parent/'results'
data=np.genfromtxt(folder/'mixed.csv',delimiter=',',names=True)
t=data['t']
plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','DejaVu Sans'],'axes.unicode_minus':False,
                     'font.size':10,'axes.spines.right':False,'axes.spines.top':False,
                     'axes.edgecolor':'#a7bbc8','xtick.color':'#405365','ytick.color':'#405365',
                     'text.color':'#172f43','axes.titlecolor':'#172f43'})
fig,axs=plt.subplots(2,2,figsize=(11,6.7))
fig.subplots_adjust(left=.075,right=.97,bottom=.09,top=.805,hspace=.50,wspace=.23)
teal,blue,orange='#008775','#255793','#cd5f21'
fig.text(.075,.927,'轮腿机器人   /   升降、前进与转向联合测试',fontsize=18,weight='bold')
fig.text(.075,.87,'三维多体仿真     ·     轮地摩擦系数 0.70     ·     六电机力矩控制     ·     采样周期 2 ms',color='#446376',fontsize=11)
for ax in axs.flat:
    ax.grid(axis='y',color='#dde6ec');ax.set_xlim(0,7);ax.set_xlabel('时间 (s)')
def line(ax,y,col,label,style='-'):
    ax.plot(t,y,style,lw=1.7,c=col,label=label)
def finish(ax,title):
    ax.set_title(title,loc='left',pad=7,weight='bold')
    ax.legend(frameon=False,loc='upper right',fontsize=9)
a,b,c,d=axs.flat
line(a,data['left']*1000,teal,'左腿')
line(a,data['right']*1000,blue,'右腿')
line(a,data['target']*1000,orange,'目标','--')
a.set_ylim(87,212);finish(a,'腿长 (mm)')
line(b,data['actual_path']*1000,blue,'实际')
line(b,data['ref_path']*1000,orange,'目标','--')
b.set_ylim(-40,640);finish(b,'沿车头方向累计位移 (mm)')
line(c,np.rad2deg(data['yaw']),teal,'实际')
line(c,np.rad2deg(data['ref_yaw']),orange,'目标','--')
c.set_ylim(-4,56);finish(c,'航向角 (°)')
line(d,data['friction_ratio'],blue,'切向力 / 法向力')
d.axhline(.7,color=orange,ls='--',lw=1.6,label='摩擦系数')
d.set_ylim(0,1.03);finish(d,'轮地接触力比值 · 取两轮较大值')
fig.savefig(folder/'tracking.png',dpi=135)
