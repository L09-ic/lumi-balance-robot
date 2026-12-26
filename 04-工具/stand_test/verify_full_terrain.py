"""Closed-loop SBUS -> host firmware -> quantized MIT torques -> MuJoCo.
Run with wheel_sim/.venv. Plant rates are ideal. With filtered=True the firmware estimates angles
from simulated specific force and body rates.
"""
import math
import sys
import tempfile
from collections import deque
from pathlib import Path

import mujoco as mj
import numpy as np
import verify_full_state as host
from verify_full_control import plant_sample

sys.path.insert(0, str(host.HERE.parent / "wheel_sim" / "contact"))
import plant


def simulate(lib, name, events, seconds, step_mm=0, initial=150, mu=.7, drag=False, measure=False, filtered=False, kind="patch", wall_x=.9,
             drop_angle=None, observe=None, up_angle=0, stairs=None, transient_cap=None, substeps=4):
    if drop_angle is not None:
        assert kind == "down" and measure and filtered and step_mm > 0
    assert substeps>=4
    xml = plant.model(mu=mu,step=.002/substeps)
    if step_mm and kind in ("up", "down", "wall"):
        # Both tires encounter a square edge. The wall can be moved for a longer run-up.
        h = step_mm/1000
        if kind == "down":
            xml = xml.replace('name="floor"', f'name="floor" pos="0 0 {-h}"')
            if drop_angle is None:
                patch = '<geom type="box" size="2 2 .1" pos="-1.1 0 -.1" contype="1" conaffinity="2"/>'
            else:
                # Top edge x + y*tan(angle) = wall_x. The lower plane is
                # continuous, so either wheel can touch down first.
                a = math.radians(drop_angle)
                sn, cs = math.sin(a), math.cos(a)
                length = (wall_x+3.1)/2
                patch = (f'<geom type="box" size="{length} 12 .1" '
                         f'pos="{wall_x-length*cs} {-length*sn} -.1" '
                         f'quat="{math.cos(a/2)} 0 0 {math.sin(a/2)}" '
                         'contype="1" conaffinity="2"/>')
        else:
            edge = wall_x
            if up_angle and kind=="up":
                a=math.radians(up_angle)
                patch=(f'<geom type="box" size="6 8 {h/2}" '
                       f'pos="{edge+6*math.cos(a)} {6*math.sin(a)} {h/2}" '
                       f'quat="{math.cos(a/2)} 0 0 {math.sin(a/2)}" contype="1" conaffinity="2"/>')
            else:
                patch = f'<geom type="box" size="6 2 {h/2}" pos="{6+edge} 0 {h/2}" contype="1" conaffinity="2"/>'
        if stairs is not None:
            count, tread = stairs
            assert kind=="down" and drop_angle==0 and count>=2 and tread>0
            xml=xml.replace(f'name="floor" pos="0 0 {-h}"',f'name="floor" pos="0 0 {-count*h}"')
            for level in range(1,count):
                x=wall_x+(level-.5)*tread
                patch+=(f'<geom type="box" size="{tread/2} 12 {h/2}" '
                        f'pos="{x} 0 {-(level+.5)*h}" contype="1" conaffinity="2"/>')
        xml = xml.replace("<worldbody>", "<worldbody>" + patch)
    elif step_mm:
        # 25 cm long raised patch in the left tire track only.
        patch = (f'<geom type="box" size=".125 .065 {step_mm/2000}" '
                 f'pos=".90 .1325 {step_mm/2000}" contype="1" conaffinity="2"/>')
        if stairs is not None:
            count, tread = stairs
            assert kind=="down" and drop_angle==0 and count>=2 and tread>0
            xml=xml.replace(f'name="floor" pos="0 0 {-h}"',f'name="floor" pos="0 0 {-count*h}"')
            for level in range(1,count):
                x=wall_x+(level-.5)*tread
                patch+=(f'<geom type="box" size="{tread/2} 12 {h/2}" '
                        f'pos="{x} 0 {-(level+.5)*h}" contype="1" conaffinity="2"/>')
        xml = xml.replace("<worldbody>", "<worldbody>" + patch)
    p = mj.MjModel.from_xml_string(xml)
    if drag:
        # Asymmetric breakaway approximation from verify_chatter.trial.
        for joint in ("LA","LE","LW","RA","RE","RW"):
            idx = p.joint(joint).dofadr[0]
            p.dof_frictionloss[idx] = .28 if joint.endswith("W") else .15
            p.dof_solref[idx,0] = .002
            p.dof_solimp[idx,:2] = .999
    d = mj.MjData(p)
    _, start = plant.start(length=initial/1000)
    d.qpos[:] = start.qpos
    mj.mj_forward(p, d)
    out = host.Vec()
    s = host.Sample(*plant_sample(d))
    for _ in range(150):
        state = lib.run_tick(s, out, host.LOW, 0, host.ERR)
    assert state == host.READY
    assert lib.run_tick(s, out, host.HIGH, 0, host.ERR) == host.ENABLING
    delay = deque([np.zeros(6), np.zeros(6)])
    effort = np.zeros(6)
    rows = []
    stops = plant.StopMonitor(p)
    previous_velocity = d.qvel[:3].copy()
    lib.inject_acc.argtypes = [host.F]*3
    lib.estimated_roll.restype = lib.estimated_pitch.restype = host.F
    tires = [p.geom(side+"tire").id for side in "LR"]
    buf = np.empty(6)
    # MIT wire bounds are verified in replay_full.c. The plant has its own
    # torque/speed curve, independent of the firmware's normal wheel caps.
    joint = plant.JOINT["output_limit_Nm"]
    if transient_cap is not None:
        assert stairs and joint<=transient_cap<=plant.JOINT['peak_output_Nm']
        joint=transient_cap
        for key in plant.HIP_NAMES:
            p.actuator(key).ctrlrange[:]=np.array([-joint,joint])/plant.JOINT["ratio"]
    motor_caps = np.array([joint, joint, plant.WHEEL_CAP]*2)
    floor = p.geom("floor").id
    for k in range(int(seconds * 500)):
        if k in events:
            for ch, value in zip((2, 3, 4), events[k]):
                lib.rc_set(ch, value)
        a = plant_sample(d)
        if filtered:
            acc = (d.qvel[:3]-previous_velocity)/plant.DT
            previous_velocity[:] = d.qvel[:3]
            acc[2] += 9.81
            # The fixture holds the IMU level at enable. Exclude the model's
            # unsupported initial settling transient from the sensor stream.
            g = d.xmat[1].reshape(3,3).T @ acc / 9.81
            if drop_angle is not None:
                g = np.clip(g, -6., 6.)
            lib.inject_acc(*(g if k >= 100 else [0., 0., 1.]))
        state = lib.run_tick(host.Sample(*a), out, host.HIGH, 0, host.ERR)
        if stairs and state!=host.HOLD and not lib.host_error_count():
            break
        assert state == host.HOLD and not lib.host_error_count(), lib.host_error_text()
        delay.append(np.array(out))
        effort += (1 - math.exp(-.002/.006)) * (delay.popleft() - effort)
        if drag:
            for joint, ratio in (("LW", 1.2 if effort[2]>0 else .70),
                                 ("RW", 1.0 if effort[5]>0 else 1.06)):
                idx = p.joint(joint).dofadr[0]
                p.dof_frictionloss[idx] = .09+(.28*ratio-.09)*math.exp(-(d.qvel[idx]/.24)**2)
        omega = np.array(a[6:12])
        cap = plant.available_torque(motor_caps, omega, effort)
        if transient_cap is not None:
            # Extra current is assumed only in braking quadrants, with
            # the original rated curve retained when driving a joint.
            normal=np.array([plant.JOINT["output_limit_Nm"],plant.JOINT["output_limit_Nm"],plant.WHEEL_CAP]*2)
            cap=np.where(omega*effort<0,cap,plant.available_torque(normal,omega,effort))
        d.ctrl[:] = np.clip(effort, -cap, cap) / p.actuator_gear[:, 0]
        low = landed = 0
        body_contact = False
        min_load = 1e6
        for _ in range(substeps):
            mj.mj_step(p, d)
            stops.sample(d)
            if measure and k >= 100:
                loads = [0., 0.]
                for j, contact in enumerate(d.contact):
                    # MuJoCo can report the tire first against a box and
                    # second against a plane.
                    tire = contact.geom[0] if contact.geom[0] in tires else contact.geom[1]
                    if drop_angle is not None and tire not in tires:
                        # Keep the failed trajectory in the matrix instead of
                        # aborting the other trials when the case hits ground.
                        body_contact = True
                        continue
                    if kind == "wall" and tire not in tires:
                        continue
                    assert tire in tires, f"non-tire contact {contact.geom}"
                    mj.mj_contactForce(p,d,j,buf)
                    idx = tires.index(tire)
                    loads[idx] += buf[0]
                    if drop_angle is not None and floor in contact.geom and buf[0] > .1:
                        landed |= 1 << idx
                min_load = min(min_load, *loads)
                if min(loads)<.1:
                    low += 2./substeps
        hips = np.abs(np.degrees([a[i] for i in (0, 1, 3, 4)]))
        rows.append([k/500, lib.read_cmd_speed(), lib.read_bal_speed(),
                     math.degrees(a[12]), math.degrees(a[13]),
                     min(hips.min()-27.5, 83.5-hips.max()),
                     lib.read_bal_length(0)*1000, lib.read_bal_length(1)*1000,
                     lib.read_path()-lib.read_bal_iref(), lib.read_motion_used(),
                     lib.read_cmd_leg()*1000, lib.read_bal_yaw()-lib.read_bal_yawref(),
                     d.qpos[0], lib.read_cmd_turn(), a[16], low, min_load,
                     lib.read_path(), d.qpos[1], lib.read_target_speed(),
                     math.degrees(lib.estimated_pitch()), math.degrees(lib.estimated_roll()),
                     math.atan2(d.xmat[1,3], d.xmat[1,0]),
                     d.qvel[0], lib.read_hits(), lib.read_blocked(), lib.read_shock_ticks(),
                     max(abs(out[2]), abs(out[5]))])
        if drop_angle is not None:
            edge_x = max(d.geom_xpos[m,0] + sn/cs*d.geom_xpos[m,1] for m in tires)
            rows[-1].extend([landed, edge_x, lib.read_drops(),
                             max(abs(out[i]) for i in (0, 1, 3, 4)), lib.read_diagonal(), int(body_contact)])
        if observe is not None:
            observe(rows[-1], d, tires, out, a, stops)
        if body_contact or max(abs(a[12]), abs(a[13])) > .35 or lib.read_tolerant():
            break
    r = np.array(rows)
    if drop_angle is not None:
        return r, lib.read_tolerant(), stops.ms
    if not step_mm:
        assert not lib.read_drops(), f"{name} false drop on flat floor"
        assert not r[:, 24].any(), f"{name} false impact on flat floor"
    if measure:
        hits = np.flatnonzero(r[:, 24])
        entry = f" entry={r[max(0, hits[0]-4), 23]:.3f}" if len(hits) else ""
        assert len(r)==seconds*500 and not stops.hits and not lib.read_tolerant(), (
            f"t={r[-1,0]:.3f}s hip_margin={r[:,5].min():.2f} "
            f"stops={stops.ms:.1f}ms tol={lib.read_tolerant()}{entry}")
        assert np.isfinite(r).all()
        return r
    print(f"{name:14} t={len(r)/500:5.2f} vpk={abs(r[:,2]).max():.3f} "
          f"pitch={abs(r[:,3]).max():.2f} roll={abs(r[:,4]).max():.2f} "
          f"margin={r[:,5].min():5.2f} leg={r[:,6:8].min():.1f}..{r[:,6:8].max():.1f} "
          f"tail={abs(r[-250:,2]).max():.3f} mode={r[-1,9]:.0f} "
          f"tol={lib.read_tolerant()} stops={stops.ms:.1f}", flush=True)
    if "--trace" in sys.argv:
        np.savetxt(work / (name+".csv"), r, delimiter=",", fmt="%.6f")
    assert len(r) == seconds*500 and np.isfinite(r).all(), name
    assert not stops.hits and lib.read_tolerant()==0 and r[:,5].min()>0, name
    assert abs(r[:,3:5]).max()<12, name
    if drag:
        # Wheel stick-slip gives brief speed spikes even before launch.
        # Compare with the same plant at rest and also bound actual body sway.
        tail = r[-250:]
        assert abs(tail[:,2]).max() <= abs(r[:1600,2]).max()
        assert abs(tail[:,2]).mean() < .035 and np.ptp(tail[:,12]) < .006
        assert abs(r[:,2]).max() > (.6 if step_mm else 2.9)
    else:
        assert abs(r[-250:,2]).max()<.05, name
    if name in ("full", "reverse", "drag_full", "drag_reverse", "drag_patch"):
        distance = r[:,12] * (-1 if "reverse" in name else 1)
        recoil = distance.max()-distance[-1]
        print(f"  rollback={1000*recoil:.1f} mm, final body span={np.ptp(r[-250:,12])*1000:.2f} mm")
        assert recoil < (.060 if drag else .020), name
    assert r[-1,9]==0 and abs(r[-1,8])<.015, name
    if step_mm:
        assert r[:,12].max()>1.1 and abs(r[:,4]).max()>.3, name
    if name in ("full","reverse","reversal","fast_raise","fast_lower"):
        assert abs(r[:,1]).max()>=2.99 and abs(r[:,2]).max()<3.2, name
    if name=="reversal":
        assert r[:,2].min() < -2.9 and r[:,2].max()>2.9
    if name=="range":
        assert r[:,10].max()>199.9 and r[:,10].min()<105.1
        assert r[:,6:8].max()>199 and r[:,6:8].min()<106
    if name.startswith("fast_"):
        assert abs(r[-1,10]-(185 if name=="fast_raise" else 120))<.1
    return r


idle = (992, 992, 992)
forward = (1811, 992, 992)
reverse = (172, 992, 992)
up = (992, 1811, 992)
down = (992, 172, 992)
cases = [
    ("drag_full", {1700: forward, 6400: idle}, 25, 0, 150, .7, True),
    ("drag_reverse", {1700: reverse, 6400: idle}, 25, 0, 150, .7, True),
    ("drag_patch", {1700: (1255,992,992), 4500: idle}, 17, 10, 150, .7, True),
    ("full", {1700: forward, 6000: idle}, 21),
    ("reverse", {1700: reverse, 6000: idle}, 21),
    ("patch", {1700: (1255,992,992), 4500: idle}, 14, 5),
    ("patch10", {1700: (1255,992,992), 4500: idle}, 14, 10),
    ("range", {1700: up, 2700: down, 3900: idle}, 10),
    ("high_drive", {1700: up, 2700: forward, 5700: idle}, 20),
    ("low_drive", {1700: down, 2700: forward, 5700: idle}, 20),
    ("full_turn", {1700: (1811,992,172), 5700: idle}, 20),
    ("reversal", {1700: forward, 6200: reverse, 13600: idle}, 37),
    ("fast_lower", {1700: forward, 6200: (1811,172,992), 9400: idle}, 27),
    ("fast_raise", {1700: forward, 6200: (1811,1811,992), 9400: idle}, 27),
    ("patch15", {1700: (1255,992,992), 4500: idle}, 14, 15),
    ("patch20", {1700: (1255,992,992), 4500: idle}, 14, 20),
    ("patch_full", {1700: forward, 5500: idle}, 21, 10),
    ("low_mu", {1700: forward, 6000: idle}, 21, 0, 150, .35),
    ("start120", {100: forward, 3700: idle}, 17, 0, 120),
]
if __name__ == "__main__":
    work = Path(tempfile.mkdtemp(dir=host.ROOT / "99-临时文件"))
    print(work, flush=True)
    dll = host.build_full(work)
    ctx = host.Context(work, dll, None, None, None, None)
    failed = []
    try:
        for case in cases:
            try:
                simulate(ctx.fresh_full(), *case)
            except AssertionError as error:
                failed.append(case[0])
                print("FAIL", case[0], error)
    finally:
        ctx.unload()
    assert not failed, failed
    print(f"PASS {len(cases)} firmware closed-loop cases")
