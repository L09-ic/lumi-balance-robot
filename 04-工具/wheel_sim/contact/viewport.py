"""Qt/OpenGL view. CAD meshes are visual only, poses come from MuJoCo."""
from pathlib import Path
import math
import struct
import gzip
import numpy as np
from PyQt5 import QtWidgets as W
from OpenGL import GL as g, GLU as glu

PARTS=['chassis']+[s+k for s in 'LR' for k in ('A','Alower','Elower','E','wheel')]
PALETTE=[(.37,.51,.67),(1,.65,.15),(.63,.75,.88),(1,.49,.09),
         (.02,.73,.66),(.67,.78,.9),(.39,.53,.7),(.13,.18,.24),
         (.79,.43,.19),(.43,.73,.84)]

def meshes():
    with gzip.open(Path(__file__).with_name('live.mesh'),'rb') as f:
        while head:=f.read(16):
            group,color,n,m=struct.unpack('<4I',head)
            vertices=np.frombuffer(f.read(12*n),'<f4').reshape(-1,3)
            indices=np.frombuffer(f.read(12*m),'<u4').reshape(-1,3)
            tri=vertices[indices]
            normals=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
            normals/=np.maximum(np.linalg.norm(normals,axis=1,keepdims=True),1e-12)
            yield group,color,tri.reshape(-1,3),np.repeat(normals,3,axis=0)

class Scene(W.QOpenGLWidget):
    def __init__(self,sim):
        super().__init__()
        self.sim=sim
        self.detail=0
        self.home()
        self.setMinimumSize(310,210)
        self.setToolTip('拖动旋转视角，滚轮缩放，双击恢复')
        self.ids=[sim.p.body(name).id for name in PARTS]

    def home(self):
        self.az=(0,-.94,.94)[self.detail] if self.detail else -.65
        self.el=.29 if self.detail else .41
        self.distance=.18 if self.detail else .83
        self.update()

    def select_view(self,index):
        self.detail=index
        self.home()

    def mousePressEvent(self,e):
        self.cursor_pos=e.pos()

    def mouseMoveEvent(self,e):
        delta=e.pos()-self.cursor_pos
        self.cursor_pos=e.pos()
        self.az-=delta.x()*.009
        self.el=np.clip(self.el+delta.y()*.008,.025,1.54)
        self.update()

    def mouseDoubleClickEvent(self,e):
        self.home()

    def wheelEvent(self,e):
        self.distance=np.clip(self.distance*math.exp(-e.angleDelta().y()*.001),.08 if self.detail else .38,4.)
        self.update()

    def initializeGL(self):
        g.glClearColor(.078,.119,.18,1.)
        g.glEnable(g.GL_DEPTH_TEST)
        g.glEnable(g.GL_MULTISAMPLE)
        g.glEnable(g.GL_COLOR_MATERIAL)
        g.glColorMaterial(g.GL_FRONT_AND_BACK,g.GL_AMBIENT_AND_DIFFUSE)
        g.glLightModelfv(g.GL_LIGHT_MODEL_AMBIENT,[.40,.43,.49,1.])
        g.glLightModeli(g.GL_LIGHT_MODEL_TWO_SIDE,g.GL_TRUE)
        for n,key in enumerate((g.GL_LIGHT0,g.GL_LIGHT1)):
            g.glEnable(key)
            g.glLightfv(key,g.GL_DIFFUSE,[.78-.45*n]*3+[1.])
        # Compile once, then supply only the rigid transforms each frame.
        self.layers=2*len(PARTS)+8
        self.base=g.glGenLists(self.layers)
        batches=list(meshes())
        g.glEnableClientState(g.GL_VERTEX_ARRAY)
        g.glEnableClientState(g.GL_NORMAL_ARRAY)
        for i in range(self.layers):
            g.glNewList(self.base+i,g.GL_COMPILE)
            for group,color,v,n in batches:
                if group!=i:continue
                if i<2*len(PARTS):g.glColor3f(*PALETTE[color])
                g.glVertexPointerf(v)
                g.glNormalPointerf(n)
                g.glDrawArrays(g.GL_TRIANGLES,0,len(v))
            g.glEndList()
        g.glDisableClientState(g.GL_VERTEX_ARRAY)
        g.glDisableClientState(g.GL_NORMAL_ARRAY)
        self.context().aboutToBeDestroyed.connect(self.cleanup)

    def cleanup(self):
        self.makeCurrent()
        g.glDeleteLists(self.base,self.layers)
        self.doneCurrent()

    def paintGL(self):
        s=self.sim
        d=s.d
        g.glClear(g.GL_COLOR_BUFFER_BIT|g.GL_DEPTH_BUFFER_BIT)
        g.glMatrixMode(g.GL_PROJECTION)
        g.glLoadIdentity()
        glu.gluPerspective(36,self.width()/max(1,self.height()),.012,14)
        g.glMatrixMode(g.GL_MODELVIEW)
        g.glLoadIdentity()
        x,y=d.xpos[1,:2]
        rise=0. if self.detail else max(0.,d.xpos[1,2]-.21)
        z=.144+.52*rise
        if self.detail:
            x,y,z=d.xpos[s.wheels[self.detail-1]]
        ca,sa=math.cos(self.az),math.sin(self.az)
        distance=self.distance+.75*rise
        dist=distance*math.cos(self.el)
        glu.gluLookAt(x+ca*dist,y+sa*dist,z+distance*math.sin(self.el),x,y,z,0,0,1)
        g.glLightfv(g.GL_LIGHT0,g.GL_POSITION,[1,-2,3,0])
        g.glLightfv(g.GL_LIGHT1,g.GL_POSITION,[-1,2,1,0])
        g.glDisable(g.GL_LIGHTING)
        g.glLineWidth(1.)
        g.glBegin(g.GL_LINES)
        for i in range(-50,51):
            g.glColor3f(*((.17,.255,.335) if i%5==0 else (.115,.181,.25)))
            a,b=round(x*2)/2+.1*i,round(y*2)/2+.1*i
            g.glVertex3f(a,y-5,0);g.glVertex3f(a,y+5,0)
            g.glVertex3f(x-5,b,0);g.glVertex3f(x+5,b,0)
        g.glEnd()
        g.glEnable(g.GL_BLEND)
        g.glColorMask(True,True,True,False)
        g.glBlendFunc(g.GL_SRC_ALPHA,g.GL_ONE_MINUS_SRC_ALPHA)
        g.glBegin(g.GL_TRIANGLE_FAN)
        g.glColor4f(.015,.025,.05,.85)
        g.glVertex3f(x,y,.0002)
        g.glColor4f(.015,.025,.05,0)
        for j in range(49):
            g.glVertex3f(x+.24*math.cos(j*math.pi/24),y+.24*math.sin(j*math.pi/24),.0002)
        g.glEnd()
        g.glDisable(g.GL_BLEND)
        g.glColorMask(True,True,True,True)
        g.glEnable(g.GL_LIGHTING)
        mat=np.eye(4)
        for i,bid in enumerate(self.ids):
            if self.detail and (i==0 or (i-1)//5+1!=self.detail):continue
            mat[:3,:3]=d.xmat[bid].reshape(3,3)
            mat[:3,3]=d.xpos[bid]
            g.glPushMatrix()
            g.glMultMatrixd(mat.T.copy())
            if not self.detail:g.glCallList(self.base+i)
            g.glCallList(self.base+i+len(PARTS))
            if i==0:
                for j,until in enumerate(s.flash_until):
                    g.glColor3f(*((1.,.06,.02) if d.time<until else (.93,.64,.12)))
                    g.glCallList(self.base+2*len(PARTS)+j)
            g.glPopMatrix()
        g.glDisable(g.GL_LIGHTING)
        # Arrow shows the latest push for 0.4 s after release.
        if not self.detail and s.last_push>=0 and d.time<s.last_push+.4:
            g.glColor3f(1.,.43,.14)
            g.glLineWidth(4.)
            delta=s.force/np.linalg.norm(s.force)
            tip=d.xpos[1,:2]+delta*.18
            side=np.array([-delta[1],delta[0]])
            g.glBegin(g.GL_LINES)
            for point in (tip-.22*delta,tip-.04*delta+.025*side,tip-.04*delta-.025*side):
                g.glVertex3f(*tip,.31);g.glVertex3f(*point,.31)
            g.glEnd()
