"""Offline fixed-height rig regression. No debug probe, serial or motor access."""
import ctypes as ct
import os
from pathlib import Path
import shutil
import tempfile
import verify as v


def fixture(lib,case):
    _,d=v.start()
    s,out=v.sample(d),v.Vec()
    lib.status_text.restype=lib.last_report.restype=ct.c_char_p

    def run(ticks,sw,err=15,cmd=0):
        for _ in range(ticks):
            state=lib.run_tick(s,out,sw,cmd,err)
            if state!=v.HOLD:
                assert not any(out)
        return state

    def color(rgb):
        assert [lib.led_pixel(i) for i in range(30)]==[rgb]*30

    # Boot high is inert: raise CH6 only after a low first.
    assert run(320,1792)==v.MONITOR
    color(0xff7300)

    if case in ("gr-missing","gr-zero","gr-unknown"):
        err={"gr-missing":41,"gr-zero":42,"gr-unknown":43}[case]
        assert run(140,192,err)==v.MONITOR
        assert run(140,1792,err)==v.MONITOR
        assert lib.enabled_hubs()==lib.enabled_hips()==0
        return

    if case in ("gr-mixed","gr-matched","gr-stock"):
        err={"gr-mixed":15,"gr-matched":44,"gr-stock":45}[case]
        assert run(120,192,err)==v.READY
        assert run(1,1792,err)==v.ENABLING
        assert run(12,1792,err)==v.HOLD
        lib.read_path.restype=lib.read_speed.restype=lib.read_torque.restype=v.F
        for k in range(1,401):
            # Cross +/-12.5 motor rad in both directions. Use a consistent
            # mechanical wheel speed on both buses for each register pair.
            speed=4. if k<=200 else -4.
            s[8]=s[11]=speed
            s[2]=s[5]=.008*min(k,400-k)
            assert run(1,1792,err)==v.HOLD
            assert abs(lib.read_path()-.068*s[2])<.0001
            for j in (2,5):
                assert abs(lib.read_speed(j)-speed)<.061
                assert abs(out[j]-lib.read_torque(j))<.006
        # Equivalent shaft limits under the assumed torque scaling.
        stock_cap=.60*(268/17)/(3591/187)
        for sign in (1,-1):
            s[12]=sign*.25
            s[8]=s[11]=sign*4.
            assert run(120 if lib.revision in (27,28,29,30) else 15,1792,err)==v.HOLD
            if lib.revision in (27,28,29,30):
                # At speed the bias fades and the base LQR saturates at .60.
                assert abs(out[2]-sign*.60)<.006
                assert abs(out[5]-sign*.56)<.006
                s[8]=s[11]=0.
                assert run(120,1792,err)==v.HOLD
                assert abs(out[2]-sign*.70)<.006
                assert abs(out[5]-sign*.56)<.006
            else:
                assert abs(out[2]-sign*(.60 if err==44 else stock_cap))<.006
                assert abs(out[5]-sign*(stock_cap if err==45 else .60))<.006
                if err==45:
                    assert abs(out[2]-out[5])<.0001
        assert run(1,192,err)==v.TRIPPED and run(2,192,err)==v.MONITOR
        return

    if case in ("left-still","right-still"):
        assert run(120,192)==v.READY
        assert run(1,1792)==v.ENABLING
        assert run(12,1792)==v.HOLD
        # Both driven forward, only one hub reporting speed. Brief
        # asymmetry during breakaway must clear when both start turning.
        s[12]=.12
        moving=11 if case=="left-still" else 8
        s[moving]=4.
        assert run(50,1792)==v.HOLD
        s[8]=s[11]=4.
        assert run(5,1792)==v.HOLD
        s[19-moving]=0.
        assert run(59,1792)==v.HOLD
        assert run(1,1792)==v.TRIPPED
        assert lib.status_text()==(b"LW_STILL" if moving==11 else b"RW_STILL")
        assert run(15,1792)==v.TRIPPED and lib.off_status()==63
        return

    # Passive CAN error-passive / bus-off / pending TX / sticky RX overflow
    # must not latch a TRIPPED state.
    if case in ("buswait","epwait","epfresh","txstuck","rfwait"):
        err={"buswait":4,"epwait":33,"epfresh":37,"txstuck":35,"rfwait":36}[case]
        assert run(120,192,err)==v.MONITOR
        assert lib.status_text()==b"CHECK_DRIVES"
        color(0xff7300)
        assert run(240,192)==v.READY
        color(0xff)
        assert run(1,1792)==v.ENABLING
        assert lib.enabled_hubs()==2 and lib.enabled_hips()==4
        assert run(4,1792)==v.HOLD
        color(0xff00)
        assert run(1,192)==v.TRIPPED and run(2,192)==v.MONITOR
        return

    # Losing SBUS during ENABLING must not auto-arm when the link returns high.
    if case=="sbloss":
        assert run(100,192)==v.READY
        assert run(1,1792)==v.ENABLING
        assert run(5,1792,2)==v.TRIPPED
        assert run(120,1792)==v.TRIPPED
        assert run(180,192)==v.READY
        assert run(1,1792)==v.ENABLING
        assert run(4,1792)==v.HOLD
        color(0xff00)
        return

    # First all-six enable attempt misses RW; disable, then retry while high.
    if case=="ackretry":
        assert run(100,192)==v.READY
        color(0xff)
        assert run(1,1792,34)==v.ENABLING
        assert lib.enabled_hubs()==2 and lib.enabled_hips()==4
        assert run(4,1792,34)==v.ENABLING   # 8 ms: old 6 ms timeout would fail
        assert run(12,1792,34)==v.TRIPPED    # 30 ms timeout
        color(0xff0000)
        assert lib.off_status()==63
        assert run(140,1792,34)==v.HOLD
        color(0xff00)
        assert lib.enabled_hubs()==4 and lib.enabled_hips()==8
        assert run(1,192)==v.TRIPPED and run(2,192)==v.MONITOR
        return

    # Optional USB-TTL line errors must not latch the serial emergency stop.
    if case=="uartnoise":
        assert run(180,192,39)==v.READY
        color(0xff)
        assert run(1,1792,39)==v.ENABLING
        assert run(4,1792,39)==v.HOLD
        color(0xff00)
        assert run(1,192,39)==v.TRIPPED and run(2,192,39)==v.MONITOR
        return

    # A rejected first frame may retry while CH6 stays high.
    if case=="retry":
        assert run(100,192)==v.READY
        color(0xff)
        s[12]=38.3*v.DEG
        assert run(1,1792)==v.MONITOR and lib.status_text()==b"TILT_LIMIT"
        color(0xff0000)
        assert run(30,1792)==v.MONITOR
        s[12]=0
        assert run(70,1792)==v.HOLD
        color(0xff00)
        assert lib.enabled_hubs()==2 and lib.enabled_hips()==4
        assert run(1,192)==v.TRIPPED and run(2,192)==v.MONITOR
        return

    # 1 rad/s starting wheel speed used to be a 0.7 rad/s pre-arm rejection.
    if case=="wheel":
        assert run(100,192,0)==v.READY
        s[8]=1.
        assert run(1,1792,0)==v.ENABLING
        assert run(4,1792,0)==v.HOLD
        color(0xff00)
        assert run(1,192,0)==v.TRIPPED and run(2,192,0)==v.MONITOR
        return

    # The running 12 rad/s envelope still rejects a fast-spinning wheel.
    if case=="roll":
        assert run(100,192,0)==v.READY
        s[8]=13.
        assert run(12,192,0)==v.READY
        assert run(3,1792,0)==v.MONITOR and lib.status_text()==b"SUPPORT_LIMIT"
        color(0xff0000)
        s[8]=0
        assert run(70,1792,0)==v.HOLD
        color(0xff00)
        assert run(1,192,0)==v.TRIPPED and run(2,192,0)==v.MONITOR
        return

    # The 300 mm path trip and the other soft running envelope trips are gone:
    # driving both wheels at 5 rad/s for >1 s must stay in HOLD.
    if case=="runpath":
        assert run(100,192,0)==v.READY
        s[8]=s[11]=5.
        assert run(12,192,0)==v.READY
        assert run(1,1792,0)==v.ENABLING
        assert run(600,1792,0)==v.HOLD
        color(0xff00)
        assert run(1,192,0)==v.TRIPPED and run(2,192,0)==v.MONITOR
        return

    # A pitch beyond 15 deg in HOLD no longer trips LIMIT_PITCH.
    if case=="runtilt":
        assert run(100,192,0)==v.READY
        assert run(1,1792,0)==v.ENABLING
        assert run(4,1792,0)==v.HOLD
        s[12]=18*v.DEG
        assert run(60,1792,0)==v.HOLD
        color(0xff00)
        assert run(1,192,0)==v.TRIPPED and run(2,192,0)==v.MONITOR
        return

    # A short 105 mm stance is accepted (the old 108..127 mm start window is gone).
    if case=="length105":
        q=77.42*v.DEG
        s[0]=s[3]=q
        s[1]=s[4]=-q
        assert run(100,192)==v.READY
        assert run(1,1792)==v.ENABLING
        assert run(4,1792)==v.HOLD
        color(0xff00)
        assert run(1,192)==v.TRIPPED and run(2,192)==v.MONITOR
        return

    # Starting hip / body rates within the running envelope no longer block.
    if case=="startvel":
        assert run(100,192,0)==v.READY
        s[6]=0.4     # LA hip 0.4 rad/s (old start gate 0.3)
        s[8]=1.0     # LW wheel 1.0 rad/s (old start gate 0.7)
        s[15]=0.4    # body wy 0.4 rad/s (old start gate 0.25)
        assert run(12,192,0)==v.READY
        assert run(1,1792,0)==v.ENABLING
        assert run(4,1792,0)==v.HOLD
        color(0xff00)
        assert run(1,192,0)==v.TRIPPED and run(2,192,0)==v.MONITOR
        return

    # Boot high stays inert even after the pose is corrected; a low is required.
    if case=="boothigh":
        s[12]=38.3*v.DEG
        assert run(200,1792)==v.MONITOR
        s[12]=0
        assert run(200,1792)==v.MONITOR
        assert lib.enabled_hubs()==lib.enabled_hips()==0
        assert run(100,192)==v.READY
        assert run(1,1792)==v.ENABLING and run(4,1792)==v.HOLD
        color(0xff00)
        return

    # A 10 ms late ACK succeeds thanks to the 30 ms window; no disable happens.
    if case=="acklate":
        assert run(100,192)==v.READY
        assert run(1,1792,40)==v.ENABLING
        assert run(4,1792,40)==v.ENABLING   # 8 ms: old 6 ms would have failed
        assert run(1,1792,40)==v.HOLD       # 10 ms: RW ACK arrives
        assert lib.stop_attempts()==0 and lib.off_status()==0
        assert lib.enabled_hubs()==2 and lib.enabled_hips()==4
        color(0xff00)
        assert run(1,192)==v.TRIPPED and run(2,192)==v.MONITOR
        return

    # Enable timeout plus missing disable ACK must latch OFF_MISSING, never retry.
    if case=="offmiss_soft":
        assert run(100,192)==v.READY
        assert run(1,1792,22)==v.ENABLING
        assert lib.enabled_hubs()==2 and lib.enabled_hips()==4
        assert run(20,1792,22)==v.TRIPPED
        assert run(80,1792,22)==v.TRIPPED
        assert lib.off_status()==31 and lib.stop_attempts()==10
        assert lib.status_text()==b"OFF_MISSING"
        assert run(200,1792,22)==v.TRIPPED
        assert run(200,192,22)==v.TRIPPED
        color(0xff0000)
        return

    # CH6 low during ENABLING disables all six, then a fresh low re-arms it.
    if case=="ch6en":
        assert run(100,192)==v.READY
        assert run(1,1792)==v.ENABLING
        assert lib.enabled_hubs()==2 and lib.enabled_hips()==4
        assert run(1,192)==v.TRIPPED and lib.status_text()==b"CH6"
        assert run(100,192)==v.READY and lib.off_status()==63
        assert lib.enabled_hips()==4
        assert run(1,1792)==v.ENABLING
        assert run(4,1792)==v.HOLD
        color(0xff00)
        assert run(1,192)==v.TRIPPED and run(2,192)==v.MONITOR
        return

    if case=="upright":
        s[12]=38.3*v.DEG
        assert run(100,192)==v.READY
        for j in range(1,501):
            t=j/500
            s[12]=38.3*(1-t*t*(3-2*t))*v.DEG
            s[15]=-38.3*6*t*(1-t)*v.DEG
            assert run(1,192)==v.READY
        assert lib.enabled_hubs()==lib.enabled_hips()==0
        assert run(1,1792)==v.ENABLING and run(4,1792)==v.HOLD
        assert lib.enabled_hubs()==2 and lib.enabled_hips()==4
        assert run(1,192)==v.TRIPPED and run(2,192)==v.MONITOR
        assert lib.off_status()==63
        return
    if case=="tilt":
        s[12]=38.3*v.DEG
        assert run(100,192)==v.READY
        color(0xff)
        assert run(3,1792)==v.MONITOR and lib.status_text()==b"TILT_LIMIT"
        color(0xff0000)
        s[12]=0
        assert run(70,1792)==v.HOLD
        color(0xff00)
        assert run(1,192)==v.TRIPPED and run(2,192)==v.MONITOR
        assert lib.off_status()==63
        return
    if case=="folded":
        for i,q in zip((0,1,3,4),(81.8,-84.8,84.5,-81.9)):
            s[i]=q*v.DEG
        assert run(150,192)==v.READY
        color(0xff)
        reports=[lib.last_report() for _ in range(6)]
        assert all(b"RANGE" not in r for r in reports)
        assert sum(b"PENDING" in r for r in reports)==2
        oc=[int(val) for val in reports[0].split(b"OC10=")[1].split()[0].split(b",")]
        assert all(932<=v<=937 for v in oc),oc
        assert run(50,1792)==v.MONITOR and lib.status_text()==b"SUPPORT_LIMIT"
        s=v.sample(d)
        assert run(70,1792)==v.HOLD
        color(0xff00)
        print("Folded OC10",oc,"then normal stance -> HOLD without CH6 low")
        return
    if case in (6,7,16,17,18,19,20,25,26,27,28,31,32,"hanging"):
        if case==25:
            s[0]*=-1
        if case=="hanging":
            for i,q in zip((0,1,3,4),(21.19,-24.51,24.21,-21.37)):
                s[i]=q*v.DEG
        err=15 if case=="hanging" else case
        assert run(500,192,err)==(v.READY if case in (25,"hanging") else v.MONITOR)
        assert run(120,1792,err)==v.MONITOR
        assert lib.enabled_hips()==lib.enabled_hubs()==0
        if case in (31,32):
            assert any(b"RANGE" in lib.last_report() for _ in range(6))
        if case==7:
            reports=[lib.last_report() for _ in range(6)]
            assert all(b"to=1 " in r for r in reports)
        if case==18:
            reports=[lib.last_report() for _ in range(6)]
            assert sum(b"to=1 " in r for r in reports)==2
        color(0xff0000 if case in (25,"hanging") else 0xff7300)
        return
    assert run(3,192)==v.READY
    color(0xff)
    assert run(1,1792,2)==v.MONITOR
    assert run(100,1792)==v.MONITOR
    assert run(1,192)==v.READY
    assert run(1,1792)==v.ENABLING
    assert lib.enabled_hubs()==2 and lib.enabled_hips()==4
    assert run(10,1792)==v.HOLD
    color(0xff00)
    if case in (1,2,3,4,5,10,12,38):
        if case==10:
            s[0]=83*v.DEG
        assert run(10,1792,case,case==12)==v.TRIPPED
        if case==10:
            assert lib.status_text()==b"LIMIT_LEGS"
        color(0xff0000)
        if case in (1,4,12):
            # Keep the fault during disable: no off confirmation, so latch.
            assert run(150,192,case)==v.TRIPPED
            assert run(150,192)==run(200,1792)==v.TRIPPED
        else:
            # A runtime trip must stay latched while CH6 remains high.
            assert run(200,1792)==v.TRIPPED
            assert run(200,192)==v.READY
            color(0xff)
            if case==10:
                assert run(1,1792)==v.MONITOR and lib.status_text()==b"SUPPORT_LIMIT"
            else:
                assert run(1,1792)==v.ENABLING
                assert run(4,1792)==v.HOLD
        return
    if case=="time":
        assert run(6000,1792)==v.HOLD and lib.elapsed_ms()>12000
    assert run(1,192)==v.TRIPPED and lib.status_text()==b"CH6"
    err=case if isinstance(case,int) else 15
    # High during the disable / fresh register acquisition cannot restart it.
    state=run(150,1792,err)
    if case==29:
        assert state==v.TRIPPED and lib.off_status()==31 and lib.stop_attempts()==10
        assert run(300,192)==run(200,1792)==v.TRIPPED
        color(0xff0000)
    else:
        assert state==v.MONITOR and lib.off_status()==63
        assert b"lastOff=3F/3F" in lib.last_report()
        assert lib.stop_attempts()==(3 if case==30 else 1)
        assert lib.enabled_hubs()==2 and lib.enabled_hips()==4
        for _ in range(3):
            assert run(3,192)==v.READY
            color(0xff)
            assert run(1,1792)==v.ENABLING
            assert run(4,1792)==v.HOLD
            color(0xff00)
            assert lib.off_status()==0 and lib.elapsed_ms()<20
            assert run(1,192)==v.TRIPPED
            assert run(120,192)==v.READY and lib.off_status()==63
        assert lib.enabled_hubs()==8 and lib.enabled_hips()==16


def loaded(lib,friction,pitch=1.,theta=0.,push=0.,silent=15):
    """Start through the passive 6620-hub path then run a full contact trial."""
    import numpy as np
    from collections import deque
    p,d=v.start(length=.120,pitch=pitch*v.DEG,theta=theta*v.DEG)
    for axis,resistance in zip(("LA","LE","RA","RE"),friction):
        idx=p.joint(axis).dofadr[0]
        p.dof_frictionloss[idx]=resistance
        p.dof_solref[idx,0]=.002
        p.dof_solimp[idx,:2]=.999
    s,out=v.sample(d),v.Vec()
    lib.status_text.restype=lib.last_report.restype=ct.c_char_p
    for i in range(451):
        st=lib.run_tick(s,out,192 if i<450 else 1792,0,silent)
    assert st==v.ENABLING and not any(out)
    effort=np.zeros(6)
    delay=deque([effort.copy() for _ in range(2)])
    stops=v.StopMonitor(p)
    for k in range(3500):
        st=lib.run_tick(v.sample(d),out,1792,0,silent)
        if st!=v.HOLD:
            raise AssertionError((k,lib.last_report()))
        delay.append(np.array(out))
        effort+=(1-np.exp(-v.DT/.006))*(delay.popleft()-effort)
        d.xfrc_applied[1,0]=push if 400<=k<450 else 0.
        d.ctrl[:]=effort/p.actuator_gear[:,0]
        for _ in range(4):
            v.mj.mj_step(p,d)
            stops.sample(d)
    assert not stops.hits
    lib.next_motion.restype=ct.c_char_p
    assert not lib.next_motion()
    assert lib.elapsed_ms()==6998
    assert lib.run_tick(v.sample(d),out,192,0,silent)==v.TRIPPED and not any(out)
    assert lib.run_tick(v.sample(d),out,192,0,silent)==v.MONITOR and not any(out)
    assert lib.off_status()==63 and lib.elapsed_ms()==7000
    for ms in range(38 if lib.revision in (27,28,29,30) else 0,7000,40):
        fields=lib.next_motion().strip().split(b",")
        assert int(fields[1])==ms
        if lib.revision in (27,28,29,30):
            assert len(fields)==26 and fields[0]==f"R{lib.revision}".encode()
            assert all(0<=int(n)<=20 for n in fields[22:24])
            assert all(0<=int(n)<=1400 for n in fields[20:22])
        else:
            assert len(fields)==20 and fields[0]==b"R12"
    if lib.revision==30:
        check_trend(lib,3500)
    assert not lib.next_motion()
    ctrl=v.Control(p)
    ctrl.step(d,(.12,0,0,0))
    th,ph,roll,_,l,r=ctrl.stats[:6]
    angle=max(abs(th),abs(ph),abs(roll))/v.DEG
    err=max(abs(l-.12),abs(r-.12))*1000
    print(f"friction={friction} pitch={pitch} theta={theta} push={push}: {angle:.3f} deg {err:.3f} mm")
    assert angle<(3 if any(friction) else .5)
    assert err<(6 if any(friction) else 2)


def check_trend(lib,ticks):
    lines=[]
    for block in range(max(0,ticks//100-600),ticks//100):
        line=lib.next_motion()
        fields=line.strip().split(b",")
        assert len(fields)==10 and fields[0]==b"T30"
        assert int(fields[1])==block*200+198
        assert int(fields[3])<=int(fields[2])<=int(fields[4])
        lines.append(line)
    assert not lib.next_motion()
    return lines


def check_long_run(lib):
    """History survives a full ring wrap and is cleared on the next HOLD."""
    _,d=v.start()
    s,out=v.sample(d),v.Vec()
    lib.next_motion.restype=ct.c_char_p
    for ticks in (60237,201):
        for i in range(451):
            state=lib.run_tick(s,out,192 if i<450 else 1792,0,45)
        assert state==v.ENABLING
        for k in range(ticks):
            assert lib.run_tick(s,out,1792,0,45)==v.HOLD
        assert not lib.next_motion()
        assert lib.run_tick(s,out,192,0,45)==v.TRIPPED
        assert lib.run_tick(s,out,192,0,45)==v.MONITOR
        for i in range(min(ticks//20,250)):
            assert lib.next_motion().startswith(b"R30,")
        check_trend(lib,ticks)
    print("PASS full 120 s trend wrap and CH6 restart")


def check_windows(lib):
    """Exercise 500 Hz peaks, reversals across windows, wrap and CSV export."""
    import csv
    import fixed_capture
    _,d=v.start()
    s,out=v.sample(d),v.Vec()
    lib.read_torque.restype=lib.read_speed.restype=v.F
    lib.next_motion.restype=ct.c_char_p
    for i in range(451):
        state=lib.run_tick(s,out,192 if i<450 else 1792,0,45)
    assert state==v.ENABLING
    prev=[0.,0.]
    signs=[0,0]
    expected=[]
    for window in range(252):
        peak=[0.,0.]
        flips=[0,0]
        speeds=[[],[]]
        for i in range(20):
            k=20*window+i
            s[12]=.08 if (k//13)%2 else -.08
            s[8]=.9 if k%5==1 else -.5
            s[11]=.3 if k%7==3 else -.4
            assert lib.run_tick(s,out,1792,0,45)==v.HOLD
            for n,w in enumerate((2,5)):
                cmd=lib.read_torque(w)*min(1.,(k+1)*.1)
                peak[n]=max(peak[n],abs(cmd-prev[n]))
                prev[n]=cmd
                if abs(cmd)>=.1:
                    sign=1 if cmd>0 else -1
                    flips[n]+=int(signs[n]*sign<0)
                    signs[n]=sign
                speeds[n].append(lib.read_speed(w))
        expected.append([38+40*window]+[int(x*1000) for x in peak]+flips+
                        [int((max(x)-min(x))*1000) for x in speeds])
    assert not lib.next_motion()
    assert lib.run_tick(s,out,192,0,45)==v.TRIPPED
    assert lib.run_tick(s,out,192,0,45)==v.MONITOR
    lines=[lib.next_motion() for _ in range(250)]
    trend=check_trend(lib,252*20) if lib.revision==30 else []
    assert not lib.next_motion()
    assert max(x[3] for x in expected)>0
    for line,row in zip(lines,expected[-250:]):
        fields=line.strip().split(b",")
        assert fields[0]==f"R{lib.revision}".encode() and int(fields[1])==row[0]
        for n,(a,b) in enumerate(zip(fields[-6:],row[1:])):
            assert abs(int(a)-b)<=(0 if n in (2,3) else 1)
    with tempfile.TemporaryDirectory() as tmp:
        base=Path(tmp)/"capture"
        old=[b"R10"+b",0"*14,b"R11,38"+b",0"*18,b"R12,78"+b",0"*18]
        assert fixed_capture.capture(old+[b"R27,0,1",b"R27,bad"]+lines+trend,base)==253
        if trend:
            with base.with_suffix(".trend.csv").open() as stream:
                slow=list(csv.DictReader(stream))
            assert len(slow)==50 and int(slow[-1]["ms"])==9998
        with base.with_suffix(".csv").open() as stream:
            rows=list(csv.DictReader(stream))
        assert rows[2]["step_l_mNm"]==""
        assert int(rows[-1]["flips_l"])==expected[-1][3]
        assert int(rows[-1]["span_r_mrad_s"])>500
    print(f"PASS 252 windows, 250 retained, legacy and R{lib.revision} CSV")


def main():
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("--revision",type=int,choices=[27,28,29,30],help="default is historical R12")
    revision=parser.parse_args().revision
    cases=["gr-missing","gr-zero","gr-unknown","gr-mixed","gr-matched","gr-stock","left-still","right-still",1,2,3,4,5,6,7,10,12,16,17,18,19,20,25,26,27,28,29,30,31,32,38,
           "folded","hanging","tilt","upright","time","ch6",
           "buswait","epwait","epfresh","txstuck","rfwait","sbloss","uartnoise",
           "ackretry","acklate","offmiss_soft","ch6en",
           "retry","boothigh","wheel","roll","length105","startvel","runpath","runtilt"]
    with tempfile.TemporaryDirectory() as folder:
        v.build(folder,fixed=True,revision=revision)
        jobs=[(v.match,(.6,1.0))]+[(fixture,(k,)) for k in cases]
        jobs.extend((loaded,((0.,)*4,p,t,f,0)) for p,t,f in
                    [(0,0,0),(3,0,0),(-3,0,0),(0,3,0),(0,0,4)])
        jobs.extend((loaded,((0.,)*4,angle,0.,0.,15)) for angle in (-6.,6.))
        jobs.extend((loaded,(coeff,)) for coeff in
                    [(0.,)*4, (.15,)*4, (.18,.10,.18,.10)])
        # Both drivers retain their original GR, both gearboxes are 268/17.
        jobs.extend((loaded,((.15,)*4,angle,0.,0.,45)) for angle in (-3.,3.))
        if revision in (27,28,29,30):
            jobs.append((check_windows,()))
        if revision==30:
            jobs.append((check_long_run,()))
        for i,(test,args) in enumerate(jobs):
            path=Path(folder)/f"f{i}.dll"
            shutil.copy(Path(folder)/"test.dll",path)
            lib=ct.CDLL(str(path))
            lib.revision=revision
            try:
                test(lib,*args)
            except Exception:
                print("Failed:",test.__name__,args)
                raise
            finally:
                if os.name=="nt":
                    import _ctypes
                    _ctypes.FreeLibrary(lib._handle)
    print("PASS",len(cases),"switch/drive/stop cases,",
          sum(test is loaded for test,_ in jobs),"x 7s closed loops, dual solid LEDs")


if __name__=="__main__":
    main()
