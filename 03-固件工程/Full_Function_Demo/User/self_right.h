#ifndef SELF_RIGHT_H
#define SELF_RIGHT_H

/* Private to stand.c. All times are 2 ms control ticks except wall-clock
   deadlines. A low switch qualifies a single attempt, never a high retry. */
typedef struct {
    unsigned end_mask, sweep_mask, margin_ticks;
    int margin, check_slope;
    float settle_trim;
    uint32_t margin_start, margin_last;
    float ref_pitch, ref_roll, ref_q[N];
    int paused_motor, paused_pair;
    uint32_t paused_at;
    unsigned paused, clean_needed;
    unsigned low_ticks, calm, ticks, upright, rising_samples, rolling, contact_ticks, waiting, ready;
    uint32_t low_at, contact_at;
    int direction, active, lifted, parked_low, steep, extended;
    float shift, centre, align_bias, rate, speed, hint, residual, trim, initial[N];
} Righting;
static Righting rise;

static int sticks_centered(void)
{
    int i;
    for (i=1;i<=3;i++) {
        int delta=(int)rc_frame.ch[i]-MOTION_RAW_CENTER;
        if (delta < -MOTION_STICK_DEADBAND || delta>MOTION_STICK_DEADBAND) return 0;
    }
    return rc_ok;
}

/* During passive contact a hip can rest on the CAD stop. The ordinary
   27.5..83.5 degree balance envelope is still required for handoff. */
/* Passive only. In a resting tripod the idlers and just one tire
   support the machine. An elevated tire has a NEGATIVE estimated gap.
   Do not use this test in HOLD or to authorize wheel push. */
static const char *rise_wait="WAIT_STILL";
static int rest_valid, rest_motor, rest_extra;
static unsigned rest_end, rest_sweep;
static int rest_pair;

/* At the extension stop an encoder can read slightly past the CAD
   endpoint. Only project the contact calculation, never motor feedback.
   A short or swept companion link cannot explain this discrepancy. */
static unsigned end_geometry(Sample *pose)
{
    int n,j;
    unsigned mask=0;
    for (n=0;n<N;n+=3) {
        float qa=pose->pos[n], qe=-pose->pos[n+1];
        float amin=(rise.end_mask & (1U<<n)) ? 26*DEG : 25*DEG;
        float emin=(rise.end_mask & (1U<<(n+1))) ? 26*DEG : 25*DEG;
        if (qa>amin && qe>emin) continue;
        if (!(qa>22.5f*DEG && qe>22.5f*DEG && qa<41*DEG && qe<41*DEG)) return 0;
        for (j=n;j<n+2;j++) {
            float sign=j==n ? 1.f : -1.f;
            if (sign*pose->pos[j]<=(j==n ? amin:emin)) {
                mask|=1U<<j;
                pose->pos[j]=sign*26.743f*DEG;
            }
        }
    }
    return mask;
}

/* The wheel trails the grounded idlers. One hip of this leg is
   extended and the other folded. Identify the pair in fall coordinates
   so an apparently inverted linkage cannot use the opposite stop. */
static unsigned swept_geometry(Sample *pose)
{
    int n;
    unsigned mask=0;
    for (n=0;n<N;n+=3) {
        int hi=n+(pose->imu.pitch<0.f);
        int lo=n+(pose->imu.pitch>0.f);
        float sign=hi==n ? 1.f : -1.f;
        float h=sign*pose->pos[hi], l=-sign*pose->pos[lo];
        if (!(h>=70*DEG && h<88.5f*DEG && l>22.5f*DEG && l<40*DEG)) continue;
        if (h<79*DEG && l>25*DEG) continue;
        mask|=3U<<n;
        pose->pos[hi]=sign*fminf(h,84.138f*DEG);
        pose->pos[lo]=-sign*fmaxf(l,26.743f*DEG);
    }
    return mask;
}

static int swept_near(void)
{
    int i;
    for (i=0;i<N;i+=3) {
        float h=rise.direction>0 ? sample.pos[i] : -sample.pos[i+1];
        float l=rise.direction>0 ? -sample.pos[i+1] : sample.pos[i];
        if (h>55*DEG && l<37*DEG) return 1;
    }
    return 0;
}

static int long_pair(void)
{
    return rise.sweep_mask || (sample.pos[LA]<36*DEG && -sample.pos[LE]<36*DEG) ||
           (sample.pos[RA]<36*DEG && -sample.pos[RE]<36*DEG);
}

/* A front rest outside the ordinary window must stay still for 180 ms.
   The LED and the edge use the same qualification. */
static unsigned rise_dwell(void)
{
    return rise.extended ? 90U : rise.end_mask ? 80U : 50U;
}
static float rest_gap[2];
static int parked_check(int transient)
{
    float gyro=transient ? .30f : .22f;
    float gravity=transient ? .12f : .09f;
    const Attitude *a=&sample.imu;
    float pitch=fabsf(a->pitch),near_gap,other_gap;
    float hip=transient ? (a->pitch>0.f || long_pair() || rise.end_mask ? .60f:.56f) : .45f;
    int i,dir;
    rest_valid=rest_extra=0; rest_end=rest_sweep=0; rest_motor=-1; rest_pair=0;
    rise_wait="WAIT_STICK";
    if (!sticks_centered()) {
        /* A small stick excursion may pause LOW only. Edge and ACK are strict. */
        if (!transient || !rc_ok || a->pitch<=0.f) return 0;
        for (i=1;i<=3;i++)
            if (fabsf((float)rc_frame.ch[i]-MOTION_RAW_CENTER)>70.f) return 0;
    }
    rise_wait="WAIT_PITCH";
    if (!(pitch>26*DEG && pitch<(a->pitch>0.f ? 69.5f : 68.5f)*DEG)) return 0;
    rise_wait="WAIT_ROLL";
    if (!(fabsf(a->roll)<(a->pitch>0.f ? 8.5f:7.f)*DEG)) return 0;
    rise_wait="WAIT_GYRO";
    if (!(fabsf(a->wx)<gyro && fabsf(a->wy)<gyro && fabsf(a->wz)<gyro)) return 0;
    rise_wait="WAIT_GRAVITY";
    if (!(fabsf(imu_diag.acc[0]+sinf(a->pitch))<gravity &&
          fabsf(imu_diag.acc[1])<.16f &&
          fabsf(imu_diag.acc[2]-cosf(a->pitch))<gravity)) return 0;
    for (i=0;i<N;i++) {
        if (transient && (a->pitch<0.f || rise.end_mask) && fabsf(sample.vel[i])>=(i%3==2 ? 2.0f : .45f)) {
            if (rest_motor==-1) rest_motor=i;
            else {
                /* One short pair of passive hip reports may pause LOW.
                   Never count a wheel, a third motor or a second frame. */
                if (rest_pair || !long_pair() || rest_motor%3==2 || i!=rest_motor+3 ||
                    driver[i].tick!=driver[rest_motor].tick ||
                    !(fabsf(sample.vel[rest_motor])<.54f && fabsf(sample.vel[i])<.54f)) return 0;
                rest_pair=1;
            }
        }
        if (!(fabsf(sample.vel[i])<(i%3==2 ? (transient?2.4f:2.f) : hip))) {
            rise_wait=i%3==2 ? "WAIT_WHEEL" : "WAIT_HIP";
            return 0;
        }
    }
    rise_wait="WAIT_LINKAGE";
    dir=parked_gaps(&sample,rest_gap);
    if (pitch>32*DEG && pitch<54*DEG) {
        Sample pose=sample;
        rest_sweep=swept_geometry(&pose);
        if (rest_sweep) {
            dir=parked_gaps(&pose,rest_gap);
            if (!dir) return 0;
            rest_end=rest_sweep;
        }
    }
    if (!rest_sweep && (!dir || rise.end_mask)) {
        Sample pose=sample;
        rest_end=end_geometry(&pose);
        if (rest_end) dir=parked_gaps(&pose,rest_gap);
        if (!dir) return 0;
    }
    rest_valid=1;
    /* Both kinematic chains must solve. The lowest drive tire must
       coincide with the support plane, the other may be above it. */
    near_gap=fmaxf(rest_gap[0],rest_gap[1]);
    other_gap=fminf(rest_gap[0],rest_gap[1]);
    rise_wait="WAIT_GROUND";
    if (rest_end) {
        if (!((rest_sweep || (pitch>50*DEG && pitch<66*DEG)) && fabsf(a->roll)<6*DEG &&
              fabsf(near_gap)<.012f && other_gap>=-.095f)) return 0;
        rise_wait="WAIT_GRAVITY";
        if (!(fabsf(imu_diag.acc[0]+sinf(a->pitch))<.05f &&
              fabsf(imu_diag.acc[1]-cosf(pitch)*sinf(a->roll))<.05f &&
              fabsf(imu_diag.acc[2]-cosf(pitch)*cosf(a->roll))<(transient && rest_sweep ? .12f:.05f))) return 0;
    }
    /* A folded leg opposite a swept leg can put the unloaded tire
       105 mm above the plane. The extra range requires a much tighter
       contact fit, low roll and a valid, stationary gravity vector. */
    if (fabsf(a->roll)>=7*DEG &&
        !(fabsf(near_gap)<.014f && fabsf(imu_diag.acc[1]-cosf(pitch)*sinf(a->roll))<.045f &&
          fabsf(imu_diag.acc[2]-cosf(pitch)*cosf(a->roll))<.045f)) return 0;
    if (pitch>=67*DEG || other_gap<-.095f) {
        if (pitch>=67*DEG) rise_wait="WAIT_PITCH";
        if (dir>0 && (pitch>=68.5f*DEG || fabsf(a->roll)>=5.6f*DEG)) {
            /* Permit one extreme at a time only. Require the low tire
               and idler plane to agree and verify all gravity axes. */
            if (pitch>=68.5f*DEG && fabsf(a->roll)>=5.6f*DEG) return 0;
            rise_wait="WAIT_GROUND";
            if (!(fabsf(near_gap)<.008f && other_gap>=-.110f)) return 0;
            rise_wait="WAIT_GYRO";
            if (!(fabsf(a->wx)<.12f && fabsf(a->wy)<.12f && fabsf(a->wz)<.12f)) return 0;
            rise_wait="WAIT_GRAVITY";
            if (!(fabsf(imu_diag.acc[0]+sinf(pitch))<.035f &&
                  fabsf(imu_diag.acc[1]-cosf(pitch)*sinf(a->roll))<.035f &&
                  fabsf(imu_diag.acc[2]-cosf(pitch)*cosf(a->roll))<.035f)) return 0;
            for (i=0;i<N;i++) {
                if (!(fabsf(sample.vel[i])<(i%3==2 ? 1.f : .25f))) {
                    rise_wait=i%3==2 ? "WAIT_WHEEL" : "WAIT_HIP";
                    return 0;
                }
            }
            rest_extra=1;
        } else if (!(fabsf(near_gap)<=.014f && other_gap>=-.110f &&
              fabsf(a->roll)<(dir>0 ? 5.6f:4.5f)*DEG && fabsf(imu_diag.acc[1])<.09f &&
              fabsf(imu_diag.acc[2]-cosf(pitch))<(transient && dir>0 ? .12f:.045f))) return 0;
    } else if (!(fabsf(near_gap)<=.024f)) return 0;
    rise_wait="WAIT_STILL";
    return dir;
}

static int parked_side(void)
{
    return parked_check(0);
}

static int normal_edge(int motors, uint32_t now)
{
    int dir=motors ? parked_side() : 0;
    /* Keep partial dwell across a bounded LOW-only burst. A passive
       CAN status may be held across several interleaved register polls.
       A second burst needs a longer clean window first. */
    if (!dir && motors && !rise.extended && arm_switch==RC_LOW && rise.low_ticks>0U &&
        (rise.paused || (rise.low_ticks>=8U && rise.calm>=rise.clean_needed))) {
        const char *why=rise_wait;
        int same=parked_check(1);
        unsigned budget=same>0 && !rest_end ? 8U : ((rest_end || long_pair()) && rest_motor==-1 ? 2U:1U);
        if ((same<0 || rest_end) && rise.paused && rest_motor>=0 && rise.paused_motor==rest_motor && rise.paused_pair==rest_pair &&
            driver[rest_motor].tick==rise.paused_at && now-rise.paused_at<=16U &&
            fabsf(sample.imu.wx)<.22f && fabsf(sample.imu.wy)<.22f && fabsf(sample.imu.wz)<.22f &&
            fabsf(imu_diag.acc[0]+sinf(sample.imu.pitch))<.09f &&
            fabsf(imu_diag.acc[2]-cosf(sample.imu.pitch))<.09f) budget=9U;
        rise_wait=why;
        if (same && !rest_extra && rest_end==rise.end_mask && rest_sweep==rise.sweep_mask && same==rise.direction && rise.paused<budget) {
            if (!rise.paused) {
                rise.low_ticks-=2U;
                rise.paused_motor=rest_motor; rise.paused_pair=rest_pair;
                if (rest_motor>=0) rise.paused_at=driver[rest_motor].tick;
            }
            ++rise.paused;
            rise.calm=0;
            rise.clean_needed=((same>0 || long_pair() || rest_end) && rise.paused>1U) || rest_pair ? 14U:8U;
            return 0;
        }
    }
    if (!dir || !rc_ok || dir!=rise.direction || rest_extra!=rise.extended ||
        rest_end!=rise.end_mask || rest_sweep!=rise.sweep_mask) {
        rise.sweep_mask=dir ? rest_sweep : 0U;
        rise.end_mask=dir ? rest_end : 0U;
        rise.extended=dir && rest_extra;
        rise.low_ticks=rise.calm=rise.paused=0;
        rise.clean_needed=8U;
    }
    rise.paused=0;
    rise.direction=dir;
    if (arm_switch==RC_LOW) rise.parked_low=fabsf(sample.imu.pitch)>24*DEG;
    if (arm_switch==RC_LOW && dir) {
        rise.low_at=now;
        if (rise.calm<rise.clean_needed) ++rise.calm;
        if (rise.low_ticks+1U<rise_dwell() ||
            (rise.low_ticks+1U==rise_dwell() && rise.calm>=rise.clean_needed)) ++rise.low_ticks;
    } else if (arm_switch==RC_HIGH) {
        int edge=dir && rise.low_ticks>=rise_dwell() && now-rise.low_at<=400U;
        rise.low_ticks=rise.calm=0;
        return edge;
    } else if (now-rise.low_at>400U) rise.low_ticks=rise.calm=0;
    return 0;
}

/* Independent long-leg qualification. Count real elapsed time as well
   as 500 Hz samples. A change of the ordinary gate's pose class must
   not discard a still posture. No command is sent while qualifying. */
#define REST_MARGIN_TICKS 250U
/* Serial-only reason code for the passive long-leg check. */
static unsigned wait_hint;
static int margin_pose(float gap[2],unsigned *ends,unsigned *swept)
{
    const Attitude *a=&sample.imu;
    float pitch=fabsf(a->pitch),roll=a->roll;
    int i,n,dir=a->pitch>0.f ? 1 : -1;
    Sample pose=sample;
    unsigned candidate=0;
    *ends=*swept=0U;
    wait_hint=2;
    if (!sticks_centered()) return 0;
    wait_hint=3;
    if (!(pitch>29*DEG && pitch<66.5f*DEG && fabsf(roll)<10*DEG)) return 0;
    wait_hint=6;
    if (!(fabsf(a->wx)<.18f && fabsf(a->wy)<.18f && fabsf(a->wz)<.18f &&
          fabsf(imu_diag.acc[0]+sinf(a->pitch))<.075f &&
          fabsf(imu_diag.acc[1]-cosf(pitch)*sinf(roll))<.075f &&
          fabsf(imu_diag.acc[2]-cosf(pitch)*cosf(roll))<.075f)) return 0;
    for (i=0;i<N;i++)
        if (!(fabsf(sample.vel[i])<(i%3==2 ? 1.5f : .40f))) return 0;
    wait_hint=4;
    for (n=0;n<N;n+=3) {
        int hi=n+(dir<0), lo=n+(dir>0);
        float h=dir*sample.pos[hi], l=-dir*sample.pos[lo];
        if (!(h>16*DEG && h<94*DEG && l>16*DEG && l<94*DEG)) return 0;
        /* Signed, physically ordered chains only. A folded hip beyond
           the nominal window needs the corresponding extended link. */
        if ((h>=86*DEG && l>50*DEG) || (l>=86*DEG && h>50*DEG)) return 0;
        if (fminf(h,l)<37*DEG || (h>75*DEG && l<50*DEG)) candidate=1U;
        if (h>60*DEG && l<50*DEG) *swept|=3U<<n;
        if (h<30*DEG || h>81*DEG) *ends|=1U<<hi;
        if (l<30*DEG || l>81*DEG) *ends|=1U<<lo;
        pose.pos[hi]=dir*fmaxf(26.743f*DEG,fminf(84.138f*DEG,h));
        pose.pos[lo]=-dir*fmaxf(26.743f*DEG,fminf(84.138f*DEG,l));
    }
    if (!candidate || margin_gaps(&pose,gap)!=dir) return 0;
    wait_hint=5;
    if (!(fabsf(fmaxf(gap[0],gap[1]))<.030f && fminf(gap[0],gap[1])>-.110f)) return 0;
    wait_hint=6;
    return dir;
}

static int margin_still(void)
{
    int i;
    if (!(fabsf(sample.imu.pitch-rise.ref_pitch)<1.8f*DEG &&
          fabsf(sample.imu.roll-rise.ref_roll)<1.8f*DEG)) return 0;
    for (i=0;i<N;i++)
        if (i%3!=2 && !(fabsf(sample.pos[i]-rise.ref_q[i])<2*DEG)) return 0;
    return 1;
}

static int margin_ready(void)
{
    return rise.margin_ticks>=REST_MARGIN_TICKS &&
           rise.margin_last-rise.margin_start>=498U;
}

static int margin_ack(void)
{
    unsigned ends,swept;
    if (margin_pose(rest_gap,&ends,&swept)!=rise.direction || !margin_still()) return 0;
    /* Never grant a new out-of-range joint after enabling. */
    if ((ends & ~rise.end_mask) || swept!=rise.sweep_mask) return 0;
    rest_end=rise.end_mask;
    rest_sweep=rise.sweep_mask;
    return 1;
}

static int rise_edge(int motors,uint32_t now)
{
    unsigned ends,swept;
    float gap[2];
    int dir,i,ready=margin_ready();
    int request=normal_edge(motors,now);
    if (request || !motors || !rc_ok || arm_switch==RC_LOST || rise.active) {
        rise.margin_ticks=0;
        return request;
    }
    dir=margin_pose(gap,&ends,&swept);
    if (!dir) {
        rise.margin_ticks=0;
        return 0;
    }
    if (arm_switch==RC_LOW) {
        if (!rise.margin_ticks || now-rise.margin_last>6U || !margin_still()) {
            rise.ref_pitch=sample.imu.pitch;
            rise.ref_roll=sample.imu.roll;
            for (i=0;i<N;i++) rise.ref_q[i]=sample.pos[i];
            rise.margin_start=now;
            rise.margin_ticks=0;
        }
        rise.margin_last=now;
        if (rise.margin_ticks<REST_MARGIN_TICKS) ++rise.margin_ticks;
        if (margin_ready() && rise.low_ticks<rise_dwell()) {
            rest_valid=1;
            rest_gap[0]=gap[0]; rest_gap[1]=gap[1];
        }
    } else if (arm_switch==RC_HIGH) {
        rise.margin_ticks=0;
        if (ready && now-rise.margin_last<=400U && margin_still()) {
            rise.direction=dir;
            rise.margin=1;
            rise.extended=0;
            rise.end_mask=ends;
            rise.sweep_mask=swept;
            return 1;
        }
    } else if (now-rise.margin_last>400U || !ready || !margin_still()) rise.margin_ticks=0;
    return 0;
}

static float rise_limit(float t,float cap)
{
    return t>cap ? cap : t< -cap ? -cap : t;
}

/* No position or speed target from the remote during righting. Use both
   axles' mean speed for pitch capture. Differential feedback opposes yaw. */
static const char *rise_control(uint32_t now)
{
    const Attitude *a=&sample.imu;
    int n,quiet=1,aligned=1,slow=1;
    float mean=.5f*(sample.vel[LW]+sample.vel[RW]);
    float wheel, ramp, push, fold, posture, offset=0.f, onset=18.f;
    float lean=rise.direction*a->pitch;
    unsigned k=rise.ticks++;
    if (!sticks_centered()) return "RISE_STICK";
    if (now-started>=2600U || k>=1300U) return "RISE_TIMEOUT";
    /* Allow the extra starting angle only during the initial fold
       on steep qualified starts. Wheel drive begins after tick 200. */
    if (!k) {
        rise.steep=lean>=67*DEG;
        rise.check_slope=rise.margin || long_pair() || swept_near();
    }
    if (!(lean> -24*DEG && lean<(rise.steep && k<150U ? 69.5f:68.f)*DEG && fabsf(a->roll)<14*DEG &&
          fabsf(a->wx)<6.f && fabsf(a->wy)<8.4f && fabsf(a->wz)<5.f))
        return "RISE_POSE";
    if (k<=200U && lean<22*DEG) return "RISE_MOVED";
    if (k>420U && lean>24*DEG) return "RISE_STALL";
    /* The rolling handoff on a rear rise needs a measured lift through
       the intermediate angles. A static pose alone cannot qualify. */
    if (rise.rising_samples<10U) {
        if (k>200U && lean>10*DEG && lean<32*DEG && rise.direction*a->wy<-.45f)
            ++rise.rising_samples;
        else rise.rising_samples=0;
    }
    if (lean<20*DEG) rise.lifted=1;
    if (rise.lifted && support_pair(&sample,.005f,0)) return "RISE_FALL";
    /* When both sides show similar overtravel at opposite stops,
       reduce the initial fold skew. Leave no offset after capture. */
    if (!k && rise.sweep_mask==((3U<<LA)|(3U<<RA))) {
        float bias=5*DEG, largest=0.f;
        for (n=0;n<N;n+=3) {
            float hi=rise.direction>0 ? sample.pos[n] : -sample.pos[n+1];
            float lo=rise.direction>0 ? -sample.pos[n+1] : sample.pos[n];
            bias=fminf(bias,fminf(hi-84.138f*DEG,26.743f*DEG-lo));
            largest=fmaxf(largest,fmaxf(hi-84.138f*DEG,26.743f*DEG-lo));
        }
        if (bias>1.5f*DEG && largest-bias<1.f*DEG)
            rise.centre=fminf(bias,3*DEG);
    }
    /* During a front or long-leg rear fold compare two independent pitch estimates.
       First, linearize the initial tire/idler contact error. Do not
       assume the floor is level from geometry alone. */
    if (!k && (rise.direction>0 || rise.check_slope) && fabsf(a->roll)<2*DEG) {
        Sample probe=sample;
        float gap[2], low=fmaxf(rest_gap[0],rest_gap[1]);
        if (rise.margin) {
            for (n=0;n<N;n+=3) {
                probe.pos[n]=fmaxf(26.743f*DEG,fminf(84.138f*DEG,sample.pos[n]));
                probe.pos[n+1]=-fmaxf(26.743f*DEG,fminf(84.138f*DEG,-sample.pos[n+1]));
            }
        } else if (rest_sweep) (void)swept_geometry(&probe);
        else if (rest_end) (void)end_geometry(&probe);
        probe.imu.pitch+=.01f;
        if (fabsf(low)<(rise.check_slope ? .026f:.008f) && support_gaps(&probe,gap)==rise.direction) {
            float slope=(fmaxf(gap[0],gap[1])-low)*100.f;
            if (slope*rise.direction<-.08f) rise.hint=-low/slope;
        }
    }
    /* Integrate horizontal specific force over the whole rest-to-rest
       fold. A translation or slope can bias one estimate, so require
       agreement before using any correction. */
    if (rise.hint!=0.f && k<200U) {
        float z=imu_diag.acc[1]*sinf(a->roll)+imu_diag.acc[2]*cosf(a->roll);
        rise.residual-=imu_diag.acc[0]*cosf(a->pitch)+z*sinf(a->pitch);
    }
    /* A large residual requires agreement at rest, through the
       fold, and again on both tires before correcting the attitude.
       Never alter the two-contact or hip gates that authorize drive. */
    if (k==175U && rise.check_slope &&
        fabsf(rise.hint)>2.3f*DEG && fabsf(rise.hint)<6.5f*DEG &&
        fabsf(a->wy)<.45f && fabsf(a->roll)<2*DEG) {
        float avg=rise.residual/176.f;
        if (fabsf(avg-rise.hint)<1.25f*DEG && avg*rise.hint>0.f) {
            Sample probe=sample;
            float delta=rise_limit(.15f*rise.hint+.85f*avg,5*DEG);
            probe.imu.pitch+=delta;
            if (support_pair(&probe,.009f,1)==rise.direction)
                rise.settle_trim=delta;
        }
    }
    /* Blend hips in for 50 ms (100 ms at the extended front boundary) and interpolate from the measured joints
       over 300 ms. Wait 400 ms before accelerating the wheels. */
    ramp=rise.extended ? fminf(1.f,(k+1)*.02f) :
           (k<25U ? (k+1)*.04f : 1.f);
    push=k<=200U ? 0.f : k>=255U ? 1.f : (k-200U)/55.f;
    rise.rate+=.25f*(a->wy-rise.rate);
    rise.speed+=.20f*(mean+a->wy-rise.speed);
    wheel=3.4f*a->pitch+0.340f*rise.rate+0.066f*rise_limit(rise.speed,12.f);
    /* Capture drift as upright is approached. A small CoM offset and
       gearbox drag can otherwise keep both wheels rolling at handoff. */
    if (k>430U) wheel+=rise_limit((k-430U)/150.f,1.f)*.05f*rise_limit(rise.speed,5.f);
    /* Advance the positive drive taper during rapid front lift or
       fast wheel run-up. Keep full reverse authority and the trip. */
    if (rise.direction>0 && rise.rate< -2.4f)
        onset-=rise_limit(( -2.4f-rise.rate)*1.25f,1.8f);
    if (rise.direction>0 && mean>22.f)
        onset-=rise_limit((mean-22.f)*.25f,1.25f);
    /* A speed envelope tied to the distance to upright limits the
       incoming pitch rate without reducing the initial lifting effort. */
    if (rise.lifted && lean<18*DEG && rise.direction*rise.speed>4.f) {
        float fast=-rise.direction*rise.rate;
        float near=rise_limit((18*DEG-lean)/(10*DEG),1.f);
        float target=1.00f+6.25f*fmaxf(lean,0.f);
        if (fast>target)
            wheel-=rise.direction*near*rise_limit(.36f*(fast-target),.90f);
        /* Residual drive while crossing vertical: the wheels run up
           together while angular velocity increases towards the fall.
           Use the unfiltered IMU and wheel samples against their lags. */
        if (lean<9*DEG && fast>1.1f) {
            float run=rise.direction*(mean+a->wy-rise.speed);
            float swing=rise.direction*(rise.rate-a->wy);
            if (run>.18f && swing>.025f)
                wheel-=rise.direction*rise_limit(fminf(2.10f*(run-.18f),13.f*(swing-.025f)),1.65f);
        }
        if (lean< -3*DEG) {
            float cross=rise_limit((-3*DEG-lean)/(8*DEG),1.f);
            wheel-=rise.direction*cross*rise_limit(.023f*(rise.direction*rise.speed-4.f),.28f);
        }
    }
    /* Preload with a longer leg, then pull the legs in as wheel torque
       rises (422..484 ms). Return to the capture posture at 720..920 ms. */
    fold=k<211U ? 0.f : k<242U ? (k-211U)/31.f : 1.f;
    /* Preserve the initial front fold. Rear support requires
       more hip travel to unload the rear rollers before wheel capture. */
    posture=rise.direction>0 ? 51.f+16.f*fold : 49.f+20.f*fold;
    if (k>360U) posture+=(62.f-posture)*rise_limit((k-360U)/100.f,1.f);
    /* Temporary fore/aft hip bias through capture. Fade to the
       normal loaded stance as the wheels slow. */
    if (rise.direction*rise.speed>3.f && lean<4*DEG) {
        float blend=rise_limit((4*DEG-lean)/(16*DEG),1.f);
        offset=rise.direction*blend*rise_limit(.009f*(rise.direction*rise.speed-3.f),5*DEG);
    }
    /* Integrate only during late capture. Bound the slew even if a wheel
       is slipping and discard the offset at the end of this attempt. */
    if (k>720U) {
        rise.shift=rise_limit(rise.shift+DT*.040f*rise_limit(rise.speed,6.f),5*DEG);
        offset+=rise.shift;
    }
    for (n=0;n<N;n+=3) {
        int j;
        float w=sample.vel[n+2];
        if (!(fabsf(w)<34.f)) return "RISE_WHEEL";
        if (fabsf(w)>3.f) quiet=0;
        if (!(fabsf(w)<5.f)) slow=0;
        for (j=n;j<n+2;j++) {
            float sign=j==n ? 1.f : -1.f;
            float q=sign*sample.pos[j], dq=sign*sample.vel[j];
            float target=(posture-sign*rise.direction*(1.f-fold))*DEG-sign*offset;
            /* Account for drive lag before the joint reaches the stop. */
            float margin=q+.032f*dq-75*DEG;
            /* Leave 150 ms to settle after a full-extension fold. */
            float t, blend=(rise.end_mask || rise.margin) ? fminf(1.f,k/125.f) :
                           (k<150U ? k/150.f : 1.f);
            if (rise.centre>0.f && k<320U)
                target+=sign*rise.direction*rise.centre*fminf(1.f,(320U-k)/120.f);
            if (!k) rise.initial[j]=q;
            t=9.f*(rise.initial[j]+blend*(target-rise.initial[j])-q)-.21f*dq;
            if (!(fabsf(dq)<19.f)) return "RISE_HIP";
            if (rise.margin) {
                /* Release toward mid travel only. No extra stroke or time
                   is allowed for wheel push, balance or driving. */
                if (!(q>16*DEG && q<94*DEG)) return "RISE_HIP";
                if (q<=25*DEG || q>=86*DEG) {
                    if (!(rise.end_mask & (1U<<j)) || k>=100U ||
                        (q<=25*DEG && q<rise.initial[j]-1*DEG) ||
                        (q>=86*DEG && q>rise.initial[j]+1*DEG)) return "RISE_HIP";
                }
                if (q<27.5f*DEG) t=fmaxf(t,0.f);
                /* A passive hanging leg may drift into the stop before
                   the ramp has picked up. Preload only inwards. */
                if (rise.sweep_mask && k<40U && q<=25*DEG && dq<.5f)
                    t=fmaxf(t,.75f);
                if (rise.sweep_mask && k<25U && q>=80*DEG && dq>-.5f)
                    t=fminf(t,-1.45f);
                if (q>83.5f*DEG) t=fminf(t,0.f);
            } else if ((rise.sweep_mask & (1U<<j)) && sign*rise.direction>0.f) {
                /* Move off the folded stop only. Keep raw travel, time and
                   speed guards even though the rest pose was projected. */
                if (!(q>25*DEG && q<88.5f*DEG) ||
                    (q>=86*DEG && (k>=100U || q>rise.initial[j]+1*DEG)))
                    return "RISE_HIP";
                if (q>83.5f*DEG && k<100U) t=fminf(t,0.f);
            } else if (!(q<86*DEG)) return "RISE_HIP";
            if (!rise.margin && !(q>25*DEG)) {
                /* Only the qualifying joint can start outside the passive
                   range. Fold inward with no wheel push. Fail if stuck. */
                if (!(rise.end_mask & (1U<<j)) || !(q>22.5f*DEG) ||
                    k>=100U || q<rise.initial[j]-1*DEG) return "RISE_HIP";
            }
            if ((rise.end_mask & (1U<<j)) && q<27.5f*DEG && k<100U)
                t=fmaxf(t,0.f);
            if (k>=200U && !(q>27.5f*DEG && q<83.5f*DEG)) return "RISE_TRAVEL";
            if (k>=190U && k<=200U &&
                (fabsf(q-target)>8*DEG || fabsf(dq)>1.7f)) aligned=0;
            if (fabsf(dq)>1.5f) quiet=slow=0;
            if (q<56*DEG || q>75*DEG) slow=0;
            /* Extra torque is only available in the direction away from
               the upper stop, using a 32 ms travel prediction. */
            if (k>=200U && q>60*DEG && margin>0.f) {
                t-=rise_limit(15.f*margin,1.4f);
                t=fmaxf(t,rise.direction>0 ? -2.40f : -2.85f);
            } else t=rise_limit(t,1.95f);
            torque[j]=sign*fminf(t,1.95f)*ramp;
            if (rise.margin && rise.sweep_mask && k<25U) {
                float fast=fminf(1.f,(k+1)*.2f);
                if (q<=25*DEG) torque[j]=sign*rise_limit(t,.75f)*fast;
                if (q>=80*DEG) torque[j]=sign*rise_limit(t,1.45f)*fast;
            }
        }
        /* Leave one MIT quantisation step inside the shaft-side bound. */
        torque[n+2]=rise_limit(push*(wheel+.018f*mean)-.018f*w,RISE_WHEEL_CAP-.01f)*ramp;
        /* Withdraw only positive drive along the fall direction. Preserve
           reverse braking and the independent 34 rad/s overspeed stop. */
        if (w*rise.direction>onset && torque[n+2]*rise.direction>0.f) {
            float available=fmaxf(0.f,RISE_WHEEL_CAP-.01f-.12f*(rise.direction*w-onset));
            torque[n+2]=rise_limit(torque[n+2],available);
        }
    }
    if (k>=190U && k<=200U) {
        if (aligned && fabsf(a->wy)<1.0f && support_pair(&sample,.016f,1)==rise.direction)
            ++rise.ready;
        else rise.ready=0;
        if (k==200U && !rise.waiting && rise.ready>=5U && rise.hint!=0.f && !rise.margin) {
            float avg=rise.residual/200.f;
            if (fabsf(rise.hint)>.55f*DEG && fabsf(rise.hint)<2.3f*DEG &&
                avg*rise.hint>0.f && fabsf(avg-rise.hint)<1.1f*DEG &&
                fabsf(a->wy)<.35f && fabsf(a->roll)<3*DEG) {
                Sample probe=sample;
                float correction=rise_limit(.75f*rise.hint+.25f*avg,1.8f*DEG);
                probe.imu.pitch+=correction;
                if (support_pair(&probe,.016f,1)==rise.direction) rise.trim=correction;
            }
        }
        /* A real change of stop position disappears once folded.
           Only accept a common residual on BOTH tires after realignment.
           This never participates in the check that grants wheel push. */
        if (k==200U && !rise.waiting && rise.ready>=5U && rise.centre>0.f &&
            fabsf(a->wy)<.35f && fabsf(a->roll)<2*DEG) {
            float raw[2], adjusted[2];
            Sample probe=sample;
            probe.imu.pitch+=rise.trim;
            if (support_gaps(&probe,raw)==rise.direction) {
                for (n=0;n<N;n+=3) {
                    probe.pos[n]-=rise.direction*rise.centre;
                    probe.pos[n+1]-=rise.direction*rise.centre;
                }
                if (support_gaps(&probe,adjusted)==rise.direction &&
                    raw[0]<-.0025f && raw[1]<-.0025f &&
                    fabsf(adjusted[0])<.0022f && fabsf(adjusted[1])<.0022f)
                    rise.align_bias=rise.direction*rise.centre*.65f;
            }
        }
        if (k==200U && rise.ready<5U) {
            /* Keep damping the wheels while the measured pose settles.
               Repeat the end of the alignment segment, never the push. */
            if (++rise.waiting>=125U) return "RISE_FOLD";
            rise.ticks=200U;
        }
    }
    if (k>380U && quiet && fabsf(a->pitch)<5*DEG && fabsf(a->roll)<5*DEG &&
        fabsf(a->wy)<.45f && fabsf(a->wx)<.55f && fabsf(a->wz)<.55f)
        ++rise.upright;
    else rise.upright=0;
    /* Both directions: a small static load offset may keep BOTH wheels
       rolling even after the chassis has settled. Require 100 ms of
       coherent motion and low body rates before passing to balance.
       Keep the normal startup pose check and the original deadline. */
    if (k>=930U && rise.lifted && slow &&
        (rise.direction>0 || rise.rising_samples>=10U) &&
        sample.vel[LW]*sample.vel[RW]>0.f && fabsf(sample.vel[LW]-sample.vel[RW])<1.5f &&
        fabsf(a->pitch)<8*DEG && fabsf(a->roll)<4*DEG &&
        fabsf(a->wy)<.25f && fabsf(a->wx)<.35f && fabsf(a->wz)<.35f)
        ++rise.rolling;
    else rise.rolling=0;
    return NULL;
}
#endif
