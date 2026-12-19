"""Experimental stationary jump profiles for the simulator, not a motor driver."""
from dataclasses import dataclass
import numpy as np
from plant import JOINT, BODY, LEG, RATED, DT, GEAR, available_torque
from stress import Trial, ramp

HIP=np.array([0,1,3,4])
PEAK=JOINT['peak_output_Nm']
RATED_NM=JOINT['output_limit_Nm']
# Drop the high landing setpoint near maximum compression to avoid a second launch.
RECOVER=.444

def launch_limits(cap,omega,effort,peak):
    # Conservative interpolation, no additional regenerative torque allowance.
    # Motoring: peak at stall, rated at rated speed, zero at no load.
    limits=available_torque(cap,omega,effort)
    extra=(peak-RATED_NM)*np.maximum(0.,1.-abs(omega[HIP])/RATED[HIP])
    limits[HIP]+=np.where(omega[HIP]*effort[HIP]>=0,extra,0.)
    return limits

@dataclass(frozen=True)
class Profile:
    crouch: int=98
    thrust: int=250
    pulse: int=38
    tuck: int=108
    stiffness: int=710
    damping: int=35
    extend: int=190
    ready: int=165
    span: int=100
    cushion: int=330
    pull: int=30
    width: int=32
    peak: float=PEAK
    compensate: bool=False

    def __post_init__(self):
        if not (RATED_NM<=self.peak<=PEAK and 0<self.pulse<=90 and self.pulse%2==0):
            raise ValueError('Invalid experimental pulse')

    def target(self,h):
        if h<0:
            a,b=ramp(h,-.58,.40)
            return .12+(.001*self.crouch-.12)*a,(.001*self.crouch-.12)*b
        if h>=RECOVER:return .12,0.
        a,b=ramp(h,self.extend*.001,self.span*.001)
        return (.001*(self.tuck+(self.ready-self.tuck)*a),
                .001*(self.ready-self.tuck)*b)

EXPERIMENTAL={
    '补偿跳':Profile(96,360,52,98,1100,40,218,176,88,354,108,16,compensate=True),
    '极限跳':Profile(94,290,54,94,1100,40,222,180,86,358,105,18),
}

class JumpTrial(Trial):
    profile=None
    input_estimate=0.
    previous_rates=None

    def step(self,d,cmd):
        u=super().step(d,cmd)
        if self.profile and self.profile.compensate:
            rates=np.asarray(self.housing_rates)
            if 0<=self.h<.45 and self.previous_rates is not None:
                # Replace ground odometry/yaw efforts with feedforward for the
                # reflected inertia as the lower links rotate under the wheels.
                u[2::3]=-self.input_estimate*GEAR**2*(rates-self.previous_rates)/DT
            self.previous_rates=rates
        return u

    def vertical(self,side,target,rate,l,dl,roll_force):
        p=self.profile
        if p is None or self.h<0 or self.h>=RECOVER:
            return super().vertical(side,target,rate,l,dl,roll_force)
        ms=round(self.h*1000)
        if ms<p.pulse:
            return p.thrust*(1+self.skew*side)-side*roll_force
        # Bidirectional virtual spring for retraction. No aerial position resets.
        f=p.stiffness*(target-l)+p.damping*(rate-dl)
        if ms>=p.extend:
            f+=(BODY/2+.35*LEG)*9.81
        if p.cushion<=ms<p.cushion+p.width:
            f-=p.pull
        return max(-85.,min(85.,f-side*roll_force))
