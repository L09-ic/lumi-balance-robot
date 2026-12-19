"""Offline MuJoCo balance lab. Import MuJoCo before Qt on Windows."""
from runtime import use_project_env
if __name__=='__main__':
    use_project_env()
from interactive import Simulation, DT, HEADER, JUMPS, EXPERIMENTAL, SPEED_LIMIT, np
from plant import RPM, RATED, UNLOADED, R
import sys
import time
import csv
from pathlib import Path
import os
import PyQt5
# Qt 5 can lose non-ASCII characters in the compiled prefix on Windows.
os.environ['QT_PLUGIN_PATH']=str(Path(PyQt5.__file__).parent/'Qt5'/'plugins')
from PyQt5 import QtWidgets as W, QtGui as G, QtCore as C
from PyQt5.QtCore import Qt
from viewport import Scene

STYLE="""
QWidget {font: 10pt "Microsoft YaHei UI"; color:#244057;}
QWidget#main {background:#eaf0f5;}
QFrame#card {background:white;border:1px solid #dce4ec;border-radius:10px;}
QLabel#title {font-size:15pt; font-weight:700; color:#122c41;}
QLabel#section {font-size:11pt;font-weight:700;color:#183b55;}
QLabel#hint {color:#59718a;font-size:9pt;}
QLabel#value {font: bold 15pt Consolas;color:#173b55;}
QLabel#tag {background:#d1eee6;color:#08675e;border-radius:6px;padding:5px 10px;font-weight:bold;}
QPushButton,QComboBox,QSpinBox,QDoubleSpinBox {border:1px solid #ccd9e4;border-radius:6px;
 padding:5px 9px;background:#fff;min-height:20px;}
QPushButton:hover {background:#e2f1fa;border-color:#89b2cb;}
QPushButton:pressed {background:#b6e1eb;}
QPushButton#run {background:#087e79;color:white;border-color:#087e79;font-weight:bold;}
QPushButton#run:hover {background:#08615c;}
QPushButton#push {color:#9d4809;background:#fff3e5;border-color:#f4d6ad;}
QPushButton#push:hover {background:#ffdfb8;}
QPushButton:disabled,QDoubleSpinBox:disabled {color:#9baaba;background:#f4f6f8;}
QSlider::groove:horizontal {height:5px;border-radius:2px;background:#dfe8ee;}
QSlider::sub-page:horizontal {background:#1b9b91;border-radius:2px;}
QSlider::handle:horizontal {width:14px;margin:-5px 0;border-radius:7px;background:#097c77;}
"""
def label(text,style=''):
    w=W.QLabel(text)
    w.setObjectName(style)
    return w

def button(text,fn,style=''):
    w=W.QPushButton(text)
    w.setObjectName(style)
    w.setFocusPolicy(Qt.NoFocus)
    w.clicked.connect(lambda checked:fn())
    return w

def row(layout,*items):
    line=W.QHBoxLayout()
    for item in items:
        if item is None:line.addStretch()
        else:line.addWidget(item)
    layout.addLayout(line)
    return line

def card(layout,horizontal=False):
    box=W.QFrame()
    box.setObjectName('card')
    layout.addWidget(box)
    form=(W.QHBoxLayout if horizontal else W.QVBoxLayout)(box)
    form.setContentsMargins(15,11,15,11)
    form.setSpacing(8)
    return form

class History(W.QWidget):
    def __init__(self,sim):
        super().__init__()
        self.sim=sim
        self.setMinimumHeight(80)
        self.setMaximumHeight(135)
        self.setSizePolicy(W.QSizePolicy.Expanding,W.QSizePolicy.Expanding)

    def paintEvent(self,event):
        q=G.QPainter(self)
        q.setRenderHint(G.QPainter.Antialiasing)
        w,h=self.width()-42,self.height()-18
        s=self.sim
        data=list(reversed([s.telemetry[-i-1][:4] for i in range(0,min(3000,len(s.telemetry)),5)]))
        if not data:return
        z=np.array(data)
        scale=max(2,5*np.ceil(abs(z[:,1:]).max()/5))
        for j in (0,1,2):
            q.setPen(G.QColor('#dfe8ef'))
            q.drawLine(36,int(7+h*j/2),w+36,int(7+h*j/2))
            q.setPen(G.QColor('#658198'))
            q.drawText(0,int(12+h*j/2),f'{(1-j)*scale:.0f}°')
        for j,col in enumerate(('#087e79','#dc7623','#516bcc')):
            q.setPen(G.QPen(G.QColor(col),1.8))
            xy=zip(36+w*(1+(z[:,0]-z[-1,0])/6),7+h*(1-z[:,j+1]/scale)/2)
            q.drawPolyline(G.QPolygonF([C.QPointF(x,y) for x,y in xy]))

class Panel(W.QWidget):
    def __init__(self):
        super().__init__()
        self.setObjectName('main')
        self.setWindowTitle('轮腿机器人   /   MuJoCo 实时平衡实验室 · 峰值跳跃测试')
        self.setStyleSheet(STYLE)
        self.sim=Simulation()
        self.running=True
        self.clock=time.perf_counter()
        self.accum=0.
        self.last_ui=self.last_rate=self.clock
        self.rate_t=0
        self.timer=C.QTimer(self)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        page=W.QVBoxLayout(self)
        page.setContentsMargins(17,12,17,14)
        page.setSpacing(10)
        self.badge=label('●  运行中','tag')
        self.elapsed=label('0.00 s','hint')
        self.elapsed.setMinimumWidth(155)
        self.play=button('暂停',self.toggle,'run')
        self.play.setMinimumWidth(72)
        self.speed=W.QComboBox()
        self.speed.addItems(['实时  1×','慢放  0.5×','慢放  0.2×'])
        self.step_button=button('单步  2 ms',self.single)
        self.step_button.setEnabled(False)
        row(page,label('轮腿平衡实验室','title'),label('  MuJoCo  /  离线仿真','hint'),None,
            self.badge,self.elapsed,self.speed,self.play,self.step_button,button('复位',self.reset))
        middle=W.QHBoxLayout()
        middle.setSpacing(12)
        page.addLayout(middle,1)
        left=W.QVBoxLayout()
        left.setSpacing(9)
        middle.addLayout(left,1)
        self.scene=Scene(self.sim)
        self.scene.setFocusPolicy(Qt.ClickFocus)
        left.addWidget(self.scene,5)
        self.message=label('','hint')
        self.view=W.QComboBox()
        self.view.addItems(['整车总装','左轮电机与减速箱','右轮电机与减速箱'])
        self.view.currentIndexChanged.connect(self.scene.select_view)
        row(left,self.view,self.message,None,label('拖动旋转  ·  滚轮缩放  ·  双击回正','hint'))
        metrics=card(left,True)
        self.values=[]
        for title in ['地速  m/s','腿倾角  °','俯仰  °','横滚  °','左右腿  mm','支撑力  N']:
            box=W.QVBoxLayout()
            box.setSpacing(1)
            box.addWidget(label(title,'hint'))
            val=label('—','value')
            self.values.append(val)
            box.addWidget(val)
            metrics.addLayout(box)
        trends=card(left)
        row(trends,label('姿态变化','section'),label(' 最近 6 秒','hint'),None,
            label('<font color="#087e79">● 腿倾角</font>　<font color="#dc7623">● 俯仰</font>　<font color="#516bcc">● 横滚</font>'))
        self.history=History(self.sim)
        trends.addWidget(self.history)
        sidebar=W.QScrollArea()
        sidebar.setWidgetResizable(True)
        sidebar.setFrameShape(W.QFrame.NoFrame)
        sidebar.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        sidebar.setFixedWidth(370)
        sidebar.setStyleSheet('QScrollArea,QWidget#side {background:transparent;}')
        inner=W.QWidget()
        inner.setObjectName('side')
        sidebar.setWidget(inner)
        side=W.QVBoxLayout(inner)
        side.setContentsMargins(0,0,1,0)
        side.setSpacing(7)
        middle.addWidget(sidebar)
        drive=card(side)
        row(drive,label('运动指令','section'),None,button('停车',self.stop))
        self.vel=self.slider(drive,'速度  m/s',-SPEED_LIMIT,SPEED_LIMIT,.05,0,lambda v:setattr(self.sim,'target_v',v))
        self.turn=self.slider(drive,'转向  rad/s',-1.5,1.5,.05,0,lambda v:setattr(self.sim,'target_w',v))
        self.oc=self.slider(drive,'腿长  mm',100,200,1,120,lambda v:setattr(self.sim,'target_length',v/1000))
        self.fast=button(f'高速  {SPEED_LIMIT:.1f}',lambda:self.drive(SPEED_LIMIT),'run')
        row(drive,button('直行  0.35',lambda:self.drive(.35)),button('快速  2.0',lambda:self.drive(2)),self.fast)
        self.motor_info=label('','hint')
        self.motor_info.setToolTip(f'轮端取两侧输出轴转速绝对值的较大值，关节取四台当前输出力矩绝对值的最大值。\n'
            f'24 V 估算额定 {RATED[2]*RPM:.0f} rpm，空载 {UNLOADED[2]*RPM:.0f} rpm（{UNLOADED[2]*R:.2f} m/s）。\n'
            '超过 45 rad/s 时以橙色提示超出 CAN 测试工程的轮速映射。实际驱动器设置待核对。')
        drive.addWidget(self.motor_info)
        jump=card(side)
        self.level=W.QComboBox()
        self.level.addItems([*JUMPS,*EXPERIMENTAL])
        self.level.setCurrentText('标准')
        self.level.setToolTip('补偿跳、极限跳仅供静止仿真。蹬伸时短暂开放 18 N·m，随转速降扭。\n'
                              '补偿跳按所选惯量补偿轮端。极限跳对惯量、延迟和左右差异敏感，可能触限。')
        self.jump_button=button('起跳  J',self.jump,'run')
        self.jump_info=label('','hint')
        self.jump_status=label('','hint')
        row(jump,label('跳跃','section'),self.level,self.jump_button,None,self.jump_status)
        jump.addWidget(self.jump_info)
        self.burst_info=label('','hint')
        jump.addWidget(self.burst_info)
        self.level.currentTextChanged.connect(self.refresh)
        self.limit_info=label('','hint')
        self.limit_info.setToolTip('金色为限位件，受力时闪红。LA、LE 为左侧，RA、RE 为右侧。屈为挡板，伸为挡块。')
        jump.addWidget(self.limit_info)
        force=card(side)
        row(force,label('机身推力','section'),None,label('沿车身方向','hint'))
        self.strength=self.slider(force,'推力  N',1,40,1,10)
        self.duration=self.slider(force,'持续  ms',20,500,10,100)
        self.push_buttons=[]
        for title,vec in [('向前',(1,0)),('向后',(-1,0)),('向左',(0,1)),('向右',(0,-1))]:
            self.push_buttons.append(button(title,lambda v=vec:self.push(v),'push'))
        row(force,*self.push_buttons)
        self.peaks=label('','hint')
        self.recovery=label('','hint')
        force.addWidget(self.peaks)
        force.addWidget(self.recovery)
        params=card(side)
        row(params,label('仿真参数','section'),None,label('4.95 kg   /   268∶17','hint'))
        self.grip=self.slider(params,'摩擦系数',.1,1.2,.05,.7,self.sim.friction)
        self.inertia=W.QSpinBox()
        self.inertia.setRange(0,60)
        self.inertia.setSingleStep(5)
        self.inertia.setMinimumWidth(68)
        row(params,label('附加输入惯量  ×10⁻⁶ kg·m²'),None,self.inertia)
        self.apply=button('应用惯量并复位',self.apply_model)
        self.apply.setEnabled(False)
        self.inertia.valueChanged.connect(lambda v:self.apply.setEnabled(abs(self.sim.inertia*1e6-v)>.01))
        row(params,self.apply,button('恢复默认',self.defaults))
        params.addWidget(label('惯量 0 为基线，10 可用于对照测试。','hint'))
        side.addStretch()
        row(page,label('空格  暂停 / 继续   ·   J  起跳   ·   R  复位   ·   S  停车   ·   方向键  按住行驶','hint'),None,
            button('导出最近 60 秒 CSV',self.export))
        for key,action in [('Space',self.toggle),('R',self.reset),('S',self.stop)]:
            W.QShortcut(G.QKeySequence(key),self,activated=action,autoRepeat=False)
        self.held=set()
        self.arrows={Qt.Key_Up,Qt.Key_Down,Qt.Key_Left,Qt.Key_Right}
        W.QApplication.instance().installEventFilter(self)
        area=W.QApplication.primaryScreen().availableGeometry()
        self.resize(min(1320,area.width()-40),min(958,area.height()-68))
        self.refresh()
        self.timer.start(16)

    def slider(self,layout,name,lo,hi,inc,init,fn=None):
        title=label(name)
        title.setFixedWidth(90)
        bar=W.QSlider(Qt.Horizontal)
        bar.setRange(round(lo/inc),round(hi/inc))
        bar.setFocusPolicy(Qt.NoFocus)
        val=W.QDoubleSpinBox()
        val.setDecimals(0 if inc>=1 else 2)
        val.setRange(lo,hi)
        val.setSingleStep(inc)
        val.setValue(init)
        val.setFixedWidth(76)
        val.setKeyboardTracking(False)
        bar.setValue(round(init/inc))
        def change(v):
            bar.blockSignals(True)
            bar.setValue(round(v/inc))
            bar.blockSignals(False)
            if fn:fn(v)
        val.valueChanged.connect(change)
        bar.valueChanged.connect(lambda v:val.setValue(v*inc))
        line=row(layout,title,bar,val)
        line.setStretch(1,1)
        return val

    def eventFilter(self,obj,e):
        if (e.type()==C.QEvent.KeyPress and e.key()==Qt.Key_J and not e.modifiers()
                and isinstance(obj,W.QWidget) and obj.window() is self):
            if not e.isAutoRepeat():self.jump()
            return True
        if e.type()==C.QEvent.ApplicationDeactivate and self.held:self.stop()
        if e.type() in (C.QEvent.KeyPress,C.QEvent.KeyRelease) and e.key() in self.arrows:
            if isinstance(obj,(W.QAbstractSpinBox,W.QComboBox,W.QLineEdit)) and not self.held:
                return False
            if not e.isAutoRepeat():
                (self.held.add if e.type()==C.QEvent.KeyPress else self.held.discard)(e.key())
                self.vel.setValue(.35*((Qt.Key_Up in self.held)-(Qt.Key_Down in self.held)))
                self.turn.setValue(.55*((Qt.Key_Left in self.held)-(Qt.Key_Right in self.held)))
            return True
        return super().eventFilter(obj,e)

    def drive(self,v):
        self.turn.setValue(0)
        self.vel.setValue(v)
        self.setFocus()

    def stop(self):
        self.held.clear()
        self.drive(0)

    def push(self,direction):
        self.sim.push(direction,self.strength.value(),self.duration.value())
        self.setFocus()
        self.refresh()

    def jump(self):
        self.sim.jump(self.level.currentText())
        self.setFocus()
        self.refresh()

    def toggle(self):
        if self.sim.error:return
        self.running=not self.running
        self.clock=time.perf_counter()
        self.refresh()

    def single(self):
        if not self.running:self.sim.step()
        self.refresh()

    def reset(self):
        self.stop()
        self.oc.setValue(120)
        self.sim.reset()
        self.accum=0
        self.last_rate=self.clock=time.perf_counter()
        self.rate_t=0
        self.elapsed.setText('0.00 s')
        self.refresh()

    def apply_model(self):
        self.sim.inertia=self.inertia.value()*1e-6
        self.apply.setEnabled(False)
        self.reset()

    def defaults(self):
        self.grip.setValue(.7)
        self.inertia.setValue(0)
        self.strength.setValue(10)
        self.duration.setValue(100)
        self.speed.setCurrentIndex(0)
        self.level.setCurrentText('标准')
        self.view.setCurrentIndex(0)
        self.scene.home()
        self.apply_model()

    def export(self):
        path,_=W.QFileDialog.getSaveFileName(self,'导出仿真数据',str(Path(__file__).parent/'results'/time.strftime('live_%Y%m%d_%H%M%S.csv')),'CSV (*.csv)')
        if path:
            try:
                with open(path,'w',newline='') as f:
                    f.write(HEADER+'\n')
                    csv.writer(f).writerows(self.sim.telemetry)
            except OSError as exc:W.QMessageBox.warning(self,'导出失败',str(exc))
        self.clock=time.perf_counter()

    def tick(self):
        now=time.perf_counter()
        if self.running:
            self.accum+=min(.08,now-self.clock)*(1,.5,.2)[self.speed.currentIndex()]
            while self.accum>=DT and not self.sim.error:
                self.sim.step()
                self.accum-=DT
            self.scene.update()
        self.clock=now
        if now-self.last_ui>=.055:
            self.last_ui=now
            self.refresh()
        if now-self.last_rate>=.5:
            t=self.sim.ticks*DT
            self.elapsed.setText(f'{t:.2f} s    {(t-self.rate_t)/(now-self.last_rate):.2f}×')
            self.last_rate=now
            self.rate_t=t

    def refresh(self):
        s=self.sim
        if s.error:self.running=False
        self.play.setText('暂停' if self.running else '继续')
        self.play.setEnabled(not s.error)
        self.step_button.setEnabled(not self.running and not s.error)
        idle=not s.error and s.jump_at is None
        experimental=self.level.currentText() in EXPERIMENTAL
        waiting=experimental and idle and not s.stationary()
        self.jump_button.setEnabled(idle and not waiting)
        self.level.setEnabled(idle)
        self.jump_button.setToolTip('自动调整至起跳腿长，落地后恢复设定腿长。暂停时可逐步观察')
        self.jump_status.setText('请先停车' if waiting else s.jump_stage)
        self.burst_info.setVisible(experimental)
        self.burst_info.setText(f'仅仿真    蹬伸 {EXPERIMENTAL[self.level.currentText()].pulse} ms    最近峰值 {s.hip_peak:.2f} N·m'
                                if experimental else '')
        self.jump_info.setText(f'净空 {s.jump_gap:.1f} mm    腾空 {s.air_ms:g} ms    落地 {s.landing_peak:.0f} N')
        if s.last_stop:
            title='触限' if s.stop_mask else '上次触限'
            self.limit_info.setText(f'{title}  {s.last_stop}   累计 {s.stops.ms:g} ms')
            self.limit_info.setStyleSheet('color:#bb3b19;')
        else:
            self.limit_info.setText(f'机械限位    最小余量 {s.margin:.2f}°    未触限')
            self.limit_info.setStyleSheet('color:#087e79;')
        for b in self.push_buttons:b.setEnabled(not s.error)
        t,a,b,r,v,l1,l2,n=s.state
        marker='超测试量程' if s.wheel_rpm>45*RPM else ''
        self.motor_info.setText(f'轮端 {s.wheel_rpm:.0f} rpm {marker}    关节 {s.hip_torque:.2f} / {s.hip_bound:.1f} N·m')
        self.motor_info.setStyleSheet('color:#b65312;' if marker else '')
        if not self.running:self.elapsed.setText(f'{s.ticks*DT:.3f} s')
        warning=max(abs(a),abs(b),abs(r))>20
        self.badge.setText('●  停测' if s.error else 'Ⅱ  已暂停' if not self.running else '●  超过 20°' if warning else '●  运行中')
        self.badge.setStyleSheet('background:#ffe6dc;color:#a9441b;' if s.error or warning else '')
        msg='单独显示轮端传动总成' if self.scene.detail else '网格 100 mm    /    车身跟随视角'
        if s.error:msg=s.error+'，请按 R 复位后继续'
        elif s.remaining:msg=f'施力中    /    剩余 {s.remaining*2} ms'
        elif s.stop_mask:msg='机械限位受力   /   '+s.last_stop
        elif s.jump_at is not None:msg=self.level.currentText()+'    /    '+s.jump_stage
        elif self.apply.isEnabled():msg='惯量修改尚未应用'
        self.message.setText(msg)
        for widget,value in zip(self.values,[f'{v:.2f}',f'{a:.2f}',f'{b:.2f}',f'{r:.2f}',f'{l1:.0f}/{l2:.0f}',f'{n:.1f}']):
            widget.setText(value)
        self.peaks.setText(f'最大倾角  {s.peak:.1f}°       支撑力峰值  {s.load_peak:.0f} N')
        self.recovery.setText('静止时施力可测回稳时间' if s.last_push<0 else
            '等待停车回稳' if s.recovery is None else f'撤力后回稳用时  {s.recovery:.3f} s')
        self.history.update()
        self.scene.update()

def application():
    fmt=G.QSurfaceFormat()
    fmt.setDepthBufferSize(24)
    fmt.setSamples(4)
    G.QSurfaceFormat.setDefaultFormat(fmt)
    W.QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    W.QApplication.setAttribute(Qt.AA_UseDesktopOpenGL)
    return W.QApplication(sys.argv)

if __name__=='__main__':
    app=application()
    panel=Panel()
    panel.show()
    sys.exit(app.exec_())
