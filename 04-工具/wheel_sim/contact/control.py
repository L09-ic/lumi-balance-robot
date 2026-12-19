"""2 ms feedback from joint encoders and ideal IMU. No ground-truth velocity."""
import math as m
import numpy as np
from plant import HERE, E, U, V, R, DT, BODY, LEG

COEF=np.loadtxt(HERE.parent/'results/cubic.csv',delimiter=',',skiprows=1,usecols=(1,2,3,4))
def clip(x,a):
    return max(-a,min(a,x))

def kinematics(q,p):
    # C is the lower intersection of two equal-radius circles, in body (x,down).
    a,b=U*m.cos(q),U*m.sin(q)
    c,d=U*m.cos(p),U*m.sin(p)
    dx,dz=2*E+c-a,d-b
    h=m.sqrt(V*V/(dx*dx+dz*dz)-.25)
    x,z=(a+c)*.5-h*dz,(b+d)*.5+h*dx
    l=m.hypot(x,z)
    g,i=x+E-a,z-b
    j,k=x-E-c,z-d
    det=g*k-i*j
    s=(i*a-g*b)/det
    t=(k*c-j*d)/det
    # Virtual work: transpose of [length; polar angle] Jacobian.
    return (l,m.atan2(-x,z), (x*k-z*j)*s/l, (z*g-x*i)*t/l,
            (-z*k-x*j)*s/(l*l),(z*i+x*g)*t/(l*l),
            ((-s*(g*j+i*k)-g*a-i*b)/V**2,t),
            (-s, (t*(j*g+k*i)-j*c-k*d)/V**2))

class Control:
    def __init__(self,plant):
        self.indices=[[(plant.joint(s+n).qposadr[0],plant.joint(s+n).dofadr[0])
                       for n in ('A','E','W')] for s in 'LR']
        self.path=0.
        self.speed=0.
        self.iref=0.
        self.sync=(12.,.48)
        self.com_x=0.  # configured calibration, never read plant truth
        self.guards=True
        self.pitch_bias=0.
        self.velocity_weight=.5
        self.lqr_scale=1.
        self.roll_gains=(275.,5.5,15.)
        self.yawref=0.
        self.stats=None

    def vertical(self,side,target,rate,l,dl,roll_force):
        force=(BODY/2+.35*LEG)*9.81+850*(target-l)+38*(rate-dl)-side*roll_force
        return max(0.,min(45.,force))

    def step(self,d,cmd):
        target,rate,vel,turn=cmd
        if self.guards:
            target=max(.100,min(.200,target))
            if target in (.100,.200):rate=0.
            vel,turn=clip(vel,.35),clip(turn,.60)
        self.effective=(target,rate,vel,turn)
        M=d.xmat[1]
        pitch=m.asin(clip(-M[6],1))+self.pitch_bias
        roll=m.atan2(M[7],M[8])
        yaw=m.atan2(M[3],M[0])
        wx,wy,wz=d.qvel[3:6]
        legs=[]
        omega=0.
        self.housing_rates=[]
        for side,((a,va),(e,ve),(_,vw)) in zip((1,-1),self.indices):
            l,angle,la,le,ba,be,lower_a,lower_e=kinematics(d.qpos[a],d.qpos[e])
            qa,qe=d.qvel[va],d.qvel[ve]
            # The reconfigured DM3520 already reports shaft-relative output speed.
            # Add housing motion once, without another reduction factor.
            ga,ge=lower_a if side==1 else lower_e
            self.housing_rates.append(ga*qa+ge*qe+wy)
            omega+=d.qvel[vw]+ga*qa+ge*qe+wy
            legs.append((l,angle,la,le,ba,be,la*qa+le*qe,ba*qa+be*qe))
        length=(legs[0][0]+legs[1][0])*.5
        theta=(legs[0][1]+legs[1][1])*.5+pitch
        angular=(legs[0][7]+legs[1][7])*.5+wy
        self.speed+=.35*(omega*R*.5-self.speed)
        self.path+=DT*self.speed
        self.iref+=vel*DT
        self.yawref+=turn*DT
        heading=m.remainder(self.yawref-yaw,2*m.pi)
        lfit=min(.214,max(.092,length))
        K=(COEF@[lfit**3,lfit**2,lfit,1.]).reshape(2,6)
        # Gravitational moment of a known fore/aft load about the hip.
        trim=-(BODY/2)*self.com_x/((BODY/2+LEG/2)*length)
        self.trim=trim
        # Weight the setpoint only. Keep full speed feedback and path reference.
        T,H=-K@[theta-trim,angular,clip(self.path-self.iref,.40),self.speed-self.velocity_weight*vel,-pitch,-wy]
        T*=self.lqr_scale
        H*=self.lqr_scale
        H+=BODY/2*9.81*self.com_x
        dyaw=clip(.40*heading+.115*(turn-wz),.36)
        kr,dr,cap=self.roll_gains
        roll_force=clip(kr*roll+dr*wx,cap)
        out=[]
        for side,(l,b,la,le,ba,be,dl,db) in zip((1,-1),legs):
            force=self.vertical(side,target,rate,l,dl,roll_force)
            hp=H-self.sync[0]*(b+pitch-theta)-self.sync[1]*(db+wy-angular)
            out.extend([la*force+ba*hp,le*force+be*hp,T-side*dyaw])
        self.stats=(theta,pitch,roll,yaw,legs[0][0],legs[1][0],self.path,self.speed,self.iref,self.yawref)
        return np.array(out)
