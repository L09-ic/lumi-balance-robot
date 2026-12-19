"""Run the actual Qt controls and CAD renderer without exposing the test window."""
from runtime import use_project_env
if __name__=='__main__':use_project_env()
import tempfile
from unittest.mock import patch
from live import application, Panel, Qt, W, C, Path, csv, SPEED_LIMIT
from PyQt5.QtTest import QTest

def verify():
    app=application()
    w=Panel()
    w.setAttribute(Qt.WA_DontShowOnScreen)
    w.show()
    app.processEvents()
    w.timer.stop()
    assert w.scene.isValid() and not w.scene.grabFramebuffer().isNull()
    from viewport import meshes
    assert sorted(i for i,*_ in meshes() if i>=22)==list(range(22,30))
    for index in (1,2):
        w.view.setCurrentIndex(index)
        app.processEvents()
        frame=w.scene.grabFramebuffer()
        # A missing drive layer leaves only the dark grid at the wheel center.
        assert frame.pixelColor(frame.width()//2,frame.height()//2).lightness()>65
    w.view.setCurrentIndex(0)
    s=w.sim
    def advance(count):
        for _ in range(count):s.step()
        w.refresh()
        app.processEvents()
    w.reset()
    w.play.click()
    w.step_button.click()
    assert not w.running and s.ticks==1
    w.play.click()
    w.setFocus()
    QTest.keyPress(w,Qt.Key_Up)
    assert s.target_v==.35
    QTest.keyRelease(w,Qt.Key_Up)
    assert s.target_v==0
    for button in w.push_buttons:
        w.reset()
        advance(400)
        button.click()
        advance(1600)
        print(button.text(),s.peak,s.recovery,s.error)
        assert sum(abs(r[8])+abs(r[9])>0 for r in s.telemetry)==50
        assert not s.error and s.recovery is not None
    w.reset()
    assert w.vel.minimum()==-SPEED_LIMIT and w.vel.maximum()==SPEED_LIMIT
    w.fast.click()
    assert s.target_v==SPEED_LIMIT
    advance(5500)
    assert abs(s.state[4]-SPEED_LIMIT)<.04 and not s.stops.hits
    assert '超测试量程' in w.motor_info.text()
    w.level.setCurrentText('极限跳')
    assert not w.jump_button.isEnabled()
    QTest.keyClick(w,Qt.Key_J)
    assert s.jump_at is None
    w.level.setCurrentText('标准')
    w.stop()
    advance(5000)
    assert abs(s.state[4])<.04 and not s.error and not s.stops.hits
    w.reset()
    w.drive(2.)
    advance(2900)
    assert 1.8<s.state[4]<2.1 and not s.stops.hits
    print('speed',s.state[4])
    w.stop()
    advance(3000)
    assert abs(s.state[4])<.04 and not s.error and not s.stops.hits
    w.oc.setValue(155)
    advance(1000)
    assert abs(s.state[5]-155)<1
    w.reset()
    advance(400)
    w.jump_button.click()
    advance(1000)
    assert not s.error and sum(r[7]<.1 for r in s.telemetry)>50
    assert max(r[-1] for r in s.telemetry)==s.load_peak
    print('hop normal peak',s.load_peak)
    with tempfile.TemporaryDirectory() as temp:
        path=Path(temp)/'export.csv'
        with patch.object(W.QFileDialog,'getSaveFileName',return_value=(str(path),'')):
            w.export()
        with path.open() as f:
            data=list(csv.reader(f))
        assert len(data)==1401 and all(len(r)==len(data[0]) for r in data)
    for level,lo,hi in [('轻跳',9,12),('标准',13,16),('增强',18,21),('高跳',23,26)]:
        w.reset()
        advance(400)
        w.level.setCurrentText(level)
        QTest.keyClick(w,Qt.Key_J)
        assert s.jump_at is not None and not s.jump()
        advance(1050)
        print(level,s.jump_gap,s.air_ms,s.landing_peak)
        assert lo<s.jump_gap<hi and 90<s.air_ms<165 and s.landing_peak>50
        assert s.jump_at is None and s.landed_at is not None and not s.stops.hits
        assert not s.error and max(map(abs,s.state[1:4]))<1
    for level,lo,hi in [('补偿跳',174,177),('极限跳',181,183)]:
        w.reset()
        advance(400)
        w.level.setCurrentText(level)
        w.jump_button.click()
        advance(300)
        assert s.hip_bound==18 and s.hip_peak>10 and not w.level.isEnabled()
        advance(750)
        assert s.hip_bound==5.2 and not s.error and s.landed_at and not s.stops.hits
        assert lo<s.jump_gap<hi and 300<s.air_ms<330 and s.landing_peak<400
        assert s.rebound<1
        assert f'{s.hip_peak:.2f}' in w.burst_info.text()
        print(level,s.jump_gap,s.air_ms,s.landing_peak,s.hip_peak)
    w.defaults()
    w.oc.setValue(180)
    advance(800)
    w.jump_button.click()
    advance(2050)
    assert not s.error and s.landed_at and abs(s.state[5]-180)<1
    w.defaults()
    advance(400)
    w.strength.setValue(20)
    w.push_buttons[0].click()
    advance(1800)
    assert s.stops.hits=={'LE','RE'} and s.stops.peak>0 and s.stops.over_deg<.2
    assert not s.error and s.recovery is not None and s.stops.ms>0
    print('mechanical stops',s.stops.result())
    w.grip.setValue(.35)
    w.inertia.setValue(10)
    w.apply.click()
    assert abs(s.inertia-1e-5)<1e-10 and s.p.geom('floor').friction[0]==.35
    assert s.p.dof_armature[s.dofs[2]]>.002
    w.defaults()
    w.strength.setValue(40)
    w.duration.setValue(500)
    w.push_buttons[0].click()
    advance(500)
    print('stop',s.error)
    assert s.error and not w.running
    w.defaults()
    assert not s.error and s.ticks==0
    w.play.click()
    w.timer.start(16)
    QTest.qWait(1200)
    assert s.ticks>200 and w.running
    print('ticks in 1.2s',s.ticks)
    w.close()

if __name__=='__main__':verify()
