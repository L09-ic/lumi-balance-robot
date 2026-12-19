"""Cross-check stress.csv against the trajectories and plot comparisons."""
if __name__=='__main__':
    from runtime import use_project_env
    use_project_env()
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent/'results'
def data(name, kind='trace'):
    return np.genfromtxt(root/f'{name}_{kind}.csv', names=True, delimiter=',')

def check(rows):
    for n, row in rows.items():
        if row['status']=='PASS':
            assert not row['stop_joints']
            assert float(row['peak_deg'])<=20 and float(row['max_slip'])<=.1
            assert 92<=float(row['Lmin'])<=float(row['Lmax'])<=214
            if row['mode']=='jump':
                assert float(row['air_ms'])>=20 and float(row['recover_s'])<=1
        if not (root/f'{n}_trace.csv').exists():
            continue
        d=data(n)
        np.testing.assert_allclose(np.max(abs(d['actual_mps'])),float(row['peak_mps']),atol=1e-6)
        if row['mode']=='jump':
            b=data(n,'load')
            f=b['FL']+b['FR']
            t=b['s']-float(row['landing_s'])
            np.testing.assert_allclose([b['gap_mm'].max(),f[(t>=-1e-8)&(t<.099999)].max()],
                [float(row['gap_mm']),float(row['landing_N'])],rtol=1e-6)
            gaps=(b['gap_mm']>.1)&(f<.1)
            edges=np.nonzero(np.diff(np.r_[False,gaps,False]))[0]
            np.testing.assert_allclose(max(edges[1::2]-edges[::2])*float(row['dt_ms']),float(row['air_ms']))
    for n in ('brake_0.2','smooth_2','hop_max'):
        assert 'hip_stop' in rows[n]['status'] and float(rows[n]['stop_ms'])>0
    assert rows['hop_soft']['status']=='PASS' and not rows['hop_soft']['stop_joints']
    assert float(rows['hop_soft']['landing_N'])<float(rows['hop_raw']['landing_N'])
    assert abs(float(rows['hop_finer']['gap_mm'])-float(rows['hop_soft']['gap_mm']))<.2

def plot(rows):
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','DejaVu Sans'],
                         'axes.unicode_minus':False,'font.size':10,'text.color':'#193048',
                         'axes.labelcolor':'#314963','xtick.color':'#486481','ytick.color':'#486481'})
    fig,((a,b),(c,d))=plt.subplots(2,2,figsize=(11,6.9))
    fig.subplots_adjust(left=.08,right=.975,wspace=.24,hspace=.53,bottom=.1,top=.85)
    fig.suptitle('轮腿机器人   /   快速制动与原地跳跃',fontsize=17,x=.08,ha='left',weight='bold')
    fig.text(.97,.937,'MuJoCo   ·   4.95 kg   ·   μ = 0.7   ·   平地仿真',ha='right')
    teal,red,blue='#007e78','#cb4c20','#3861a4'
    for ax,title,unit in zip((a,b,c,d),('01   从 2 m/s 指令减速','02   制动时的虚拟腿倾角',
        '03   两轮中较低一侧的离地高度','04   落地时双轮法向力之和'),('速度 (m/s)','倾角绝对值 (°)','净空 (mm)','法向力 (N)')):
        ax.set_title(title,loc='left',pad=9,weight='bold',fontsize=12)
        ax.set_ylabel(unit)
        ax.spines[:].set_visible(False)
        ax.grid(axis='y',color='#dde6ee')
        ax.set_axisbelow(True)
    for name,color in [('smooth_2',blue),('brake_1.5',teal),('brake_0.5',red)]:
        r=rows[name]
        z=data(name)
        t=z['s']-(3.15+float(r['ramp_s']))
        label=f"{r['brake_s']} s 斜坡"
        a.plot(t,z['actual_mps'],lw=2,c=color,label=label)
        b.plot(t,abs(z['leg']),lw=2,c=color)
    for ax in a,b:
        ax.set_xlim(-.25,3.25)
        ax.set_xlabel('距开始制动 (s)')
    a.legend(frameon=False,loc='upper right',fontsize=9)
    b.axhline(20,ls='--',lw=1,color='#5c6e81')
    b.text(3.2,21,'20° 筛选线',ha='right')
    for name,color,label in [('hop_raw',red,'无额外缓冲'),('hop_soft',teal,'定时缓冲')]:
        z=data(name,'load')
        t=(z['s']-.8)*1000
        c.plot(t,z['gap_mm'].clip(0),c=color,lw=2,label=label)
        d.plot(t,z['FL']+z['FR'],c=color,lw=2,label=f"{label}  {float(rows[name]['landing_N']):.0f} N")
    c.set_xlim(50,270)
    d.set_xlim(205,260)
    for ax in c,d:
        ax.set_xlabel('距蹬伸开始 (ms)')
        ax.legend(frameon=False,loc='upper right',fontsize=9)
    fig.savefig(root/'stress.png',dpi=145)
    plt.close(fig)

if __name__=='__main__':
    with (root/'stress.csv').open() as f:
        rows={r['name']:r for r in csv.DictReader(f)}
    assert len(rows)==63, 'Incomplete manoeuvre suite'
    check(rows)
    plot(rows)
    print(len(rows),'cases checked, report ready')
