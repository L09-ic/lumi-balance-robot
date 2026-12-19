"""Six motor rigid body plant. SI units. X forward, Y left, Z up."""
import math as m
import json
from pathlib import Path
import numpy as np
import mujoco as mj

HERE = Path(__file__).resolve().parent
DRIVE=json.loads((HERE.parent/'drivetrain.json').read_text(encoding='utf-8'))
JOINT=DRIVE['joint']
DRIVER=DRIVE['wheel']
assert DRIVER['driver_units']=='output_shaft'
GEAR=DRIVER['ratio_numerator']/DRIVER['ratio_denominator']
STOCK=DRIVER['stock_reference_ratio'][0]/DRIVER['stock_reference_ratio'][1]
WHEEL_CAP=DRIVER['stock_reference_output_Nm']*GEAR/STOCK
INPUT_J=DRIVER['extra_input_inertia_kg_m2']
R, TRACK, WIDTH = .068, .265, .027
RPM=30/m.pi
# 24 V output shaft references. Hold rotor speed constant across gear changes.
def shaft_rates(condition):
    j=JOINT[condition+'_output_rpm']
    w=DRIVER['stock_'+condition+'_output_rpm']*STOCK/GEAR
    return np.array([j,j,w]*2)/RPM

RATED=shaft_rates('rated')
UNLOADED=shaft_rates('unloaded')

def available_torque(cap,omega,effort):
    # Driving quadrants only. This linear approximation is not a dyno curve.
    motoring=cap*np.clip((UNLOADED-abs(omega))/(UNLOADED-RATED),0,1)
    return np.where(effort*omega>0,motoring,cap)
E, U, V = .0475, .09, .16
BODY, LEG, WHEEL, SPIN = np.array([3.150,.140,.830,.580])*(4.95/5.09)
DT = .002
MU = .7
# CAD section sweep, downward angle from the outward horizontal (cad_limits.py).
STOP_DEG=(5.86174,63.256982)
HIP_NAMES=('LA','LE','RA','RE')
def hip_range(a):
    lo,hi=map(m.radians,STOP_DEG)
    return (m.pi-hi,m.pi-lo) if a=='A' else (lo,hi)

class StopMonitor:
    """Unilateral hip reactions, sampled directly from each physics step."""
    def __init__(self,p):
        self.names={p.joint(k).id:k for k in HIP_NAMES}
        self.peak=self.over_deg=self.ms=0.
        self.hits=set()
        self.dt=p.opt.timestep*1000

    def sample(self,d):
        # Six equality rows precede joint limits. Contacts come afterwards.
        active=0
        for i in range(6,d.nefc):
            if d.efc_type[i]!=mj.mjtConstraint.mjCNSTR_LIMIT_JOINT:break
            name=self.names[d.efc_id[i]]
            torque=float(d.efc_force[i])
            self.over_deg=max(self.over_deg,-m.degrees(d.efc_pos[i]))
            self.peak=max(self.peak,torque)
            if torque>1e-4:
                self.hits.add(name)
                active|=1<<HIP_NAMES.index(name)
        if active:self.ms+=self.dt
        return active

    def result(self):
        return dict(stop_joints=' '.join(sorted(self.hits)),stop_ms=self.ms,
                    stop_peak_Nm=self.peak,stop_over_deg=self.over_deg)
CAD = np.loadtxt(HERE.parent/'cad_axes.csv',delimiter=',',skiprows=1)*.001
CAD_D = np.linalg.norm(CAD[2])
CAD_ANGLE = m.atan2(-CAD[2,0],-CAD[2,1])
assert np.allclose(np.linalg.norm(np.diff(CAD[[0,1,2,3,4,0]],axis=0),axis=1),[U,V,V,U,2*E])
assert abs(BODY+2*(LEG+WHEEL)-4.95)<1e-9

def inverse(length, angle):
    # Angle of O from vertical, expressed relative to the body.
    x,z=-length*m.sin(angle),length*m.cos(angle)
    result=[]
    for a,sign in [(-E,1),(E,-1)]:
        r=m.hypot(x-a,z)
        q=m.atan2(z,x-a)+sign*m.acos((r*r+U*U-V*V)/(2*r*U))
        b=m.atan2(z-U*m.sin(q),x-a-U*m.cos(q))
        result.extend((q,b-q))
    return result

def model(mu=MU, step=.0005, com=(0,0), pitch_scale=1., inertia=1., flat=False,
          input_j=INPUT_J, cap_scale=1.):
    # MuJoCo actuator coordinates are internal rotor units. MIT uses output units.
    if input_j<0 or cap_scale<=0: raise ValueError('Invalid drivetrain parameter')
    hip_cap=JOINT['output_limit_Nm']/JOINT['ratio']
    shaft_cap=WHEEL_CAP*cap_scale/GEAR
    # Upper- and lower-link masses from the single leg weighing.
    upper=LEG*U/(2*(U+V))
    lower=LEG*V/(2*(U+V))
    stationary=WHEEL-SPIN
    ix,iy,iz=BODY/12*np.array([.186**2+.105**2,.215**2+.105**2,.186**2+.215**2])
    disk=SPIN*R**2/2
    it=SPIN*(3*R**2+WIDTH**2)/12
    xml=f"""<mujoco model="DM wheel legs">
    <compiler angle="radian" inertiafromgeom="auto"/>
    <option timestep="{step}" gravity="0 0 -9.81" integrator="implicitfast"
      solver="Newton" cone="elliptic" iterations="50" tolerance="1e-10" impratio="20"/>
    <default>
      <joint type="hinge" axis="0 1 0" damping=".002"/>
      <geom contype="0" conaffinity="0" friction="{mu} 0.001 0.0001" condim="3"
          solref=".004 1" solimp=".95 .99 .001" rgba=".08 .55 .54 1"/>
      <site size=".003" rgba="1 .4 .1 1"/>
    </default>
    <worldbody>
     <light pos="0 -1 3" dir="0 .3 -1"/>
     <geom type="plane" name="floor" size="5 5 .1" contype="1" conaffinity="2" rgba=".76 .81 .85 1"/>
     <body name="chassis" pos="0 0 .188">
      <freejoint/>
      <inertial mass="{BODY}" pos="{com[0]} 0 {com[1]}" diaginertia="{ix} {iy*pitch_scale} {iz}"/>
      <geom name="case" type="box" size=".1075 .093 .0525" contype="2" conaffinity="1" rgba=".19 .27 .37 1"/>"""
    eq=act=''
    home=[]
    for s,side in [('L',1),('R',-1)]:
        # CAD places the wheel-side lower link on opposite branches of the two legs.
        for a,sign in [('A',-1),('E',1)]:
            host=(sign==-side)
            key=s+a
            low,high=hip_range(a)
            xml+=f"""
      <body name="{key}" pos="{sign*E} {side*.101} 0">
       <joint name="{key}" armature=".00015" limited="true" range="{low} {high}"
              solreflimit=".001 1" solimplimit=".98 .999 .001"/>
       <geom type="capsule" fromto="0 0 0 {U} 0 0" size=".009" mass="{upper}" rgba=".95 .45 .11 1"/>
       <body name="{key}lower" pos="{U} 0 0">
        <joint name="{key}k"/>
        <geom type="capsule" fromto="0 0 0 {V} 0 0" size=".006" mass="{lower}"/>
        <site name="{key}C" pos="{V} 0 0"/>"""
            if host:
                # Non-rotating wheel-end mass is fixed to the lower link.
                xml+=f"""
        <geom type="cylinder" pos="{V} {-side*.043} 0" size=".021 .04575" euler="1.5707963 0 0" mass="{stationary}" rgba=".3 .35 .4 1"/>
        <body name="{s}wheel" pos="{V} {side*(TRACK/2-.101)} 0">
         <joint name="{s}W" damping=".0005" armature="{disk*(inertia-1)+input_j*GEAR**2}"/>
         <inertial mass="{SPIN}" pos="0 0 0" diaginertia="{it} {disk} {it}"/>
         <geom name="{s}tire" type="cylinder" size="{R} {WIDTH/2}" euler="1.570796326794897 0 0" contype="2" conaffinity="1" rgba=".095 .12 .16 1"/>
         <geom type="box" pos="0 0 0" size=".055 .014 .004" rgba=".95 .54 .12 1"/>
        </body>"""
            xml+='</body></body>'
            act+=f'<motor name="{key}" joint="{key}" gear="{JOINT["ratio"]}" ctrlrange="{-hip_cap} {hip_cap}"/>'
        act+=f'<motor name="{s}W" joint="{s}W" gear="{GEAR}" ctrlrange="{-shaft_cap} {shaft_cap}"/>'
        eq+=f'<connect site1="{s}AC" site2="{s}EC" solref=".002 1" solimp=".99 .999 .001"/>'
        q=inverse(.12,0)
        q.insert(2 if side==1 else 4,0.)
        home.extend(q)
    key=' '.join(map(str,home))
    if not flat:
        xml=xml.replace('tire" type="cylinder" size="',f'tire" type="ellipsoid" condim="4" size="{R} ')
    return xml+f"""</body></worldbody>
    <equality>{eq}</equality><actuator>{act}</actuator>
    <keyframe><key name="upright" qpos="0 0 .188 1 0 0 0 {key}"/></keyframe></mujoco>"""

def start(length=.12,theta=0.,pitch=0.,roll=0.,**kw):
    plant=mj.MjModel.from_xml_string(model(**kw))
    d=mj.MjData(plant)
    mj.mj_resetDataKeyframe(plant,d,0)
    p,r=pitch/2,roll/2
    d.qpos[:7]=[length*m.sin(theta),0,R+length*m.cos(theta)+TRACK/2*abs(m.sin(roll)),
        m.cos(p)*m.cos(r),m.cos(p)*m.sin(r),m.sin(p)*m.cos(r),-m.sin(p)*m.sin(r)]
    for s in 'LR':
        for n,v in zip(('A','Ak','E','Ek'), inverse(length,theta-pitch)):
            d.joint(s+n).qpos[0]=v
    mj.mj_forward(plant,d)
    assert abs(plant.body_mass.sum()-4.95)<1e-7
    assert max(abs(d.efc_pos[:6]))<1e-7
    return plant,d
