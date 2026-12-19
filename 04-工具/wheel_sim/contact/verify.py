"""Independent regression checks for geometry, six actuators and contact results."""
import csv
import numpy as np
from plant import start,inverse,CAD,CAD_D,CAD_ANGLE,model,HERE,MU,GEAR,WHEEL_CAP,mj
from control import kinematics
from bench import RESULT,cases
from plant import HIP_NAMES,hip_range,StopMonitor

# Both limits must oppose additional travel; wheel and elbow hinges are free.
for length,direction in ((.091,-1),(.215,1)):
    pl,dl=start(length=length)
    assert int(pl.jnt_limited.sum())==4
    assert StopMonitor(pl).sample(dl)==15
    for name in HIP_NAMES:
        j=pl.joint(name)
        assert np.allclose(j.range,hip_range(name[1]))
        # Positive A torque folds, positive E torque extends.
        # Isolate the limit row from ground reaction and closed-chain loads.
        row,=np.flatnonzero((dl.efc_type==mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)&(dl.efc_id==j.id))
        reaction=dl.efc_J.reshape(-1,pl.nv)[row,j.dofadr[0]]*dl.efc_force[row]
        assert reaction*direction*(1 if name[1]=='A' else -1)>0

for length in np.linspace(.1,.2,11):
    for a in np.linspace(-.25,.25,9):
        q,k,e,j=inverse(length,a)
        z=kinematics(q,e)
        assert np.allclose(z[:2],[length,a],atol=1e-9)
        jac=np.array(z[2:6]).reshape(2,2)
        dx=1.e-7
        df=np.array([(np.subtract(inverse(length+i,a+j),inverse(length-i,a-j)))/(2*dx)
                     for i,j in [(dx,0),(0,dx)]]).T
        assert np.allclose(jac@df[[0,2]],np.eye(2),atol=1e-7)
        assert np.allclose(np.array(z[6:])@df[[0,2]],np.array([df[0]+df[1],df[2]+df[3]]),atol=1e-7)
p,d=start(length=CAD_D,theta=CAD_ANGLE)
assert p.nu==6 and p.neq==2
for s in 'LR':
    for i,body in enumerate([s+'A',s+'Alower',s+'wheel',s+'Elower',s+'E']):
        assert np.allclose(d.body(body).xpos[[0,2]]-d.qpos[[0,2]],CAD[i],atol=1e-8)
assert (HERE/'robot.xml').read_text()==model()
assert np.allclose(p.actuator_gear[:,0],[10,10,268/17]*2)
assert np.allclose(p.actuator_gear[:,0]*p.actuator_ctrlrange[:,1],[5.2,5.2,WHEEL_CAP]*2)
test,td=start(input_j=1e-5)
for side in 'LR':
    wheel=test.joint(side+'W').dofadr[0]
    assert np.isclose(test.dof_armature[wheel],1e-5*GEAR**2)
    td.qvel[wheel]=1.
    td.actuator(side+'W').ctrl[0]=.7/GEAR
mj.mj_forward(test,td)
for side in 'LR':
    assert np.isclose(td.actuator(side+'W').velocity[0],GEAR)
    assert np.isclose(td.qfrc_actuator[test.joint(side+'W').dofadr[0]],.7)
with (RESULT/'transmission.csv').open() as f:
    trials=list(csv.DictReader(f))
assert len(trials)==36 and all(np.isclose(float(r['reflected_J']),float(r['input_J'])*GEAR**2) for r in trials)
rows={r['name']:r for r in csv.DictReader((RESULT/'summary.csv').open())}
assert set(rows)=={name for name,_ in cases()}
for name in 'stand pitch5 pitch_m5 theta5 roll3 cad lift forward back left right mixed push side range_guard speed_guard'.split():
    assert rows[name]['status']=='PASS',name
    assert not rows[name]['stop_joints']
    assert abs(float(rows[name]['mu'])-MU)<1.e-8
for name in ('stand','mixed','slip','cad','lift','left','right','push','forward','back'):
    a=np.genfromtxt(RESULT/(name+'.csv'),delimiter=',',names=True)
    pose=np.loadtxt(RESULT/(name+'_pose.csv'),delimiter=',',skiprows=1)
    assert np.allclose(a['t'][::5],pose[:,0])
    for s in 'LR':
        assert np.allclose(a[s+'W_out_rad_s']*(GEAR*30/np.pi),a[s+'W_rotor_rpm'],rtol=2e-7)
    assert max(a['friction_ratio'])<=float(rows[name]['mu'])+.0001
    if name=='stand':
        assert abs(np.mean(a['normal_L'][-500:]+a['normal_R'][-500:])-4.95*9.81)<.01
    if name=='slip':
        assert max(a['slip_mps'])>.1 and rows[name]['status']!='PASS'
for key in ('height_err_mm','path_err_mm','yaw_deg'):
    assert abs(float(rows['mixed'][key])-float(rows['fine'][key]))<.05
print('99 linkage states, both CAD legs, contact forces, motion logs and step refinement OK')
print(sum(r['status']=='PASS' for r in rows.values()),'of',len(rows),'cases passed')
