#include "bench.h"
#include <math.h>

static float limit(float x, float cap)
{
    return x > cap ? cap : (x < -cap ? -cap : x);
}

int solve(Leg *r, const Sample *s, int n)
{
    const float u=0.090f, v=0.160f, e=0.0475f;
    float qa=s->pos[n], qe=s->pos[n+1], va=s->vel[n], ve=s->vel[n+1];
    float a,b,c,d,dx,dz,h,x,z,g,i,j,k,det,m,t,l;
    /* Use the measured hanging quadrant. These bounds are not calibrated stops.
       qA=pi/2+qa and qE=pi/2+qe in the contact model. */
    if (!(qa>15*DEG && qa<48*DEG && qe< -15*DEG && qe> -48*DEG)) return 0;
    a=-u*sinf(qa); b=u*cosf(qa);
    c=-u*sinf(qe); d=u*cosf(qe);
    dx=2*e+c-a; dz=d-b;
    h=v*v/(dx*dx+dz*dz)-0.25f;
    if (!(h>0.001f)) return 0;
    h=sqrtf(h);
    x=(a+c)*0.5f-h*dz; z=(b+d)*0.5f+h*dx;
    l=sqrtf(x*x+z*z);
    if (!(l>0.170f && l<0.235f && z>0)) return 0;
    g=x+e-a; i=z-b; j=x-e-c; k=z-d;
    det=g*k-i*j;
    if (!(fabsf(det)>0.0001f)) return 0;
    m=(i*a-g*b)/det; t=(k*c-j*d)/det;
    r->l=l; r->angle=atan2f(-x,z);
    r->la=(x*k-z*j)*m/l; r->le=(z*g-x*i)*t/l;
    r->ba=(-z*k-x*j)*m/(l*l); r->be=(z*i+x*g)*t/(l*l);
    r->dl=r->la*va+r->le*ve;
    r->db=r->ba*va+r->be*ve;
    return 1;
}

/* Record the hanging pose. Never write an encoder offset. */
int capture(Trial *t,const Sample *s)
{
    int k;
    Leg r;
    for (k=0;k<N;k++) {
        if (!(fabsf(s->vel[k])<0.25f && fabsf(s->pos[k])>18*DEG &&
              fabsf(s->pos[k])<34*DEG)) return 0;
        t->home[k]=s->pos[k];
    }
    for (k=0;k<2;k++) {
        if (!solve(&r,s,2*k) || !(fabsf(r.angle)<6*DEG && r.l>0.200f)) return 0;
        t->b0[k]=r.angle;
        t->peak[k]=0;
        t->half_mm_ms[k]=-1;
        t->clipped[k]=t->at_limit[k]=0;
        t->goal[k]=t->length[k]=t->l0[k]=r.l;
    }
    return fabsf(t->l0[0]-t->l0[1])<0.010f;
}

static float smooth(float x)
{
    if (x<=0) return 0;
    if (x>=1) return 1;
    return x*x*(3-2*x);
}

/* Suspended chassis only. Bring up the Jacobian with an inward-only
   radial spring. Ramp in the estimated wheel/leg weight, then unload. */
int vmc(Trial *t,const Sample *s,unsigned ms,float out[N])
{
    float ramp=smooth(ms/300.f)*smooth(((float)DURATION_MS-ms)/300.f);
    float step=smooth((ms-300.f)/400.f)*smooth((1500.f-ms)/400.f);
    float shorten[2];
    int k,n;
    if (ms>=DURATION_MS) return 0;
    for (n=0;n<N;n++) {
        float delta=(s->pos[n]-t->home[n])*(n%2?-1:1);
        if (!(delta> -1.5f*DEG && delta<10*DEG && fabsf(s->vel[n])<2.0f)) return 0;
    }
    for (k=0;k<2;k++) {
        Leg r;
        float force,moment,ta,te;
        n=2*k;
        if (!solve(&r,s,n)) return 0;
        shorten[k]=t->l0[k]-r.l;
        if (!(shorten[k]>-0.002f && shorten[k]<0.016f &&
              fabsf(r.angle-t->b0[k])<4*DEG)) return 0;
        t->length[k]=r.l;
        if (shorten[k]>t->peak[k]) t->peak[k]=shorten[k];
        t->goal[k]=t->l0[k]-0.008f*step;
        force=850*(t->goal[k]-r.l)-38*r.dl-8.55f;
        if (force>0) force=0;
        if (shorten[k]>=0.0005f && t->half_mm_ms[k]<0) t->half_mm_ms[k]=(int)ms;
        t->at_limit[k]=(force<=-PULL_LIMIT_N);
        force=limit(force,PULL_LIMIT_N);
        moment=limit(2*(t->b0[k]-r.angle)-0.12f*r.db,0.12f);
        ta=r.la*force+r.ba*moment;
        te=r.le*force+r.be*moment;
        /* Do not drive a hanging leg into its extension stop. */
        if (ta<0) ta=0;
        if (te>0) te=0;
        out[n]=ramp*limit(ta,TORQUE_LIMIT);
        out[n+1]=ramp*limit(te,TORQUE_LIMIT);
    }
    return fabsf(shorten[0]-shorten[1])<0.006f;
}
