from options import *
def tweak(name,trim=.45,cap=1.15,weight=.5,allow=False):
 u=candidate(name,cap,weight,1,120)
 mod(u/'balance.c','''    else if ((fabsf(theta)>.055f''','''    else if ((!b->motion_used || (b->speed_cmd*b->speed>0.f &&
             fabsf(b->speed)>fabsf(b->speed_cmd)+.14f)) &&
             (fabsf(theta)>.055f''')
 mod(u/'balance.c','''        if (b->stop_anchor && fabsf(b->speed)<0.075f''','''        if (b->stop_anchor && b->neutral_ticks>=175U && fabsf(b->speed)<.24f &&
            fabsf(b->path-b->iref)<.11f && fabsf(a->wy)<.35f) {
            b->motion_used=0;
            b->yawref=b->yaw;
            b->trim=0.f;
        } else if (b->stop_anchor && fabsf(b->speed)<0.075f''')
 mod(u/'fixed_motion.h','        b->trim+=0.20f*DT*error;',f'''#ifdef FULL_DEMO
        if (b->stop_anchor && !b->catch_ticks && fabsf(error)>.012f)
            b->trim+={trim:.3f}f*DT*error;
        else
#endif
        b->trim+=0.20f*DT*error;''')
 if allow:
  mod(u/'stand.c','imu_diag.moving=imu_diag.balancing && bal.motion_used;', 'imu_diag.moving=imu_diag.balancing && (bal.motion_used || bal.catch_ticks);')
 return u
if __name__=='__main__':
 tweak('I')
 tweak('J',.65)
 tweak('K',.45,1.15,.50,True)

