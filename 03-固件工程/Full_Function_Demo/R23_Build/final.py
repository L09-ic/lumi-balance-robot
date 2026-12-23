from explore import *
u=root/'R23_User'
shutil.copytree(root/'I',u)
mod(u/'main.c','FULL_FUNCTION_DEMO R22','FULL_FUNCTION_DEMO R23')
mod(u/'stand.h','unsigned catch_ticks, neutral_ticks;', '''/* Ticks at 500 Hz. Cleared on each new HOLD. */
    unsigned catch_ticks, neutral_ticks, catch_count, park_count;''')
mod(u/'stand.h','#define DROP_TICKS 200U','''/* Physical N m per wheel for the push response only, including assist.
   Collision and landing retain their own limits. */
#define PUSH_WHEEL_CAP 1.15f
#define DROP_TICKS 200U''')
mod(u/'stand.c','if (bal.catch_ticks) cap=fminf(cap,1.150f);','if (bal.catch_ticks) cap=fminf(cap,PUSH_WHEEL_CAP);')
mod(u/'stand.c','"[R22] ms=', '"[R23] ms=')
mod(u/'stand.c','"active=%d anchor=%d imu=%u tol=%u why=%s "', '"active=%d anchor=%d park=%u catch=%u imu=%u tol=%u why=%s "')
mod(u/'stand.c','(unsigned)imu_diag.fault,tolerant,tolerant_why,','bal.park_count,bal.catch_count,(unsigned)imu_diag.fault,tolerant,tolerant_why,')
mod(u/'balance.c','else if (b->neutral_ticks<500U)', 'else if (b->neutral_ticks<350U)')
mod(u/'balance.c','if (b->neutral_ticks>=120U && !b->stop_anchor) {','''/* 240 ms of slow, upright neutral. Latch once, even with persistent
       bias or drag. Never chase the wheels after the latch. */
    if (b->neutral_ticks>=120U && !b->stop_anchor) {
        ++b->park_count;''')
mod(u/'balance.c','if (b->stop_anchor && b->neutral_ticks>=175U','''/* The ordinary 250 ms settle test below can keep restarting in
           stick-slip. Hand back to the standing loop with a bounded error. */
        if (b->stop_anchor && b->neutral_ticks>=175U''')
mod(u/'balance.c','    if (b->catch_ticks) --b->catch_ticks;', '''    /* During a push let the axle catch the chassis before pulling back
       to the original parking point. Do not move the reference. At speed
       require an overrun, so a blocked wheel still uses impact detection. */
    if (b->catch_ticks) --b->catch_ticks;''')
mod(u/'balance.c','''             (fabsf(b->speed-b->speed_cmd)>.14f || fabsf(rate)>1.8f))
        b->catch_ticks=180;''','''             (fabsf(b->speed-b->speed_cmd)>.14f || fabsf(rate)>1.8f)) {
        if (!b->catch_ticks) ++b->catch_count;
        b->catch_ticks=180U;
    }''')
mod(u/'balance.c','''        float blend=assist_fraction(b->catch_ticks/150.f);
        x[2]*=1.f-0.500f*blend;
        x[3]*=1.f-0.000f*blend;''','''        /* Full relief for 60 ms, then fade back over 300 ms. */
        x[2]*=1.f-.50f*assist_fraction(b->catch_ticks/150.f);''')
mod(u/'balance.c','if (b->catch_ticks) out[i]=limit(out[i],1.150f);','if (b->catch_ticks) out[i]=limit(out[i],PUSH_WHEEL_CAP);')
mod(u/'fixed_motion.h','''        if (b->stop_anchor && !b->catch_ticks && fabsf(error)>.012f)
            b->trim+=0.450f*DT*error;
        else
#endif
        b->trim+=0.20f*DT*error;''','''        /* Use a faster integral only after a real stop outside the 12 mm
           local window. Preserve the 16 mm/s slew and trim ceiling. */
        if (b->stop_anchor && !b->catch_ticks && fabsf(error)>.012f)
            b->trim+=DT*fmaxf(-.016f,fminf(.016f,.45f*error));
        else
#endif
            b->trim+=0.20f*DT*error;''')

