from explore import *
def candidate(name,cap=1.15,weight=.5,rate=1,lock=150):
 u=design(name,cap)
 mod(u/'stand.h','unsigned catch_ticks;', '''unsigned catch_ticks, neutral_ticks;''')
 mod(u/'balance.c','''    if (b->catch_ticks) {
        x[2]*=1.000f;
        x[3]*=1.000f;
    }''',f'''    if (b->catch_ticks) {{
        float blend=assist_fraction(b->catch_ticks/150.f);
        x[2]*=1.f-{1-weight:.3f}f*blend;
        x[3]*=1.f-{1-rate:.3f}f*blend;
    }}''')
 mod(u/'balance.c','    /* Once translation ends',f'''    /* Neutral must eventually stop the moving target even when the
       velocity never crosses the normal speed capture threshold. */
    if (!b->motion_used || b->speed_cmd!=0.f || b->turn_cmd!=0.f ||
        b->stick_speed!=0.f || b->blocked || b->impact || b->drop_ticks ||
        fabsf(b->leg_rate)>.005f || fabsf(b->speed)>.28f ||
        fabsf(a->wy)>.55f || fabsf(a->wz)>.40f || fabsf(a->pitch)>.12f ||
        fabsf(a->roll)>.10f || fabsf(theta)>.12f)
        b->neutral_ticks=0;
    else if (b->neutral_ticks<500U) ++b->neutral_ticks;
    if (b->neutral_ticks>={lock}U && !b->stop_anchor) {{
        b->stop_anchor=1;
        b->iref=b->path;
        b->capture_ticks=0;
    }}
    /* Once translation ends''')
 mod(u/'balance.c','if (++b->quiet_ticks>=125U)', 'if (++b->quiet_ticks>=125U)')
 mod(u/'balance.c','fabsf(b->path-b->iref)<0.045f &&','(fabsf(b->path-b->iref)<0.045f || b->neutral_ticks>=350U) &&')
 mod(u/'stand.c','if (wheel_recovery(&bal)) cap=driver[i].tmax/hub_scale(i);',f'''if (wheel_recovery(&bal)) cap=driver[i].tmax/hub_scale(i);
            if (bal.catch_ticks) cap=fminf(cap,{cap:.3f}f);''')
 return u
if __name__=='__main__':
 candidate("G")
 candidate("H",1.25,.35,.93,75)

