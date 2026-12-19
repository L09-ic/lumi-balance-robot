"""Recompute stop angles from the SolidWorks cross sections in assembly.cache."""
if __name__=='__main__':
    from runtime import use_project_env
    use_project_env()
import numpy as np
from pathlib import Path
import struct
from plant import CAD,CAD_D,CAD_ANGLE,inverse

def parts():
    with (Path(__file__).resolve().parent.parent/'assembly.cache').open('rb') as f:
        for _ in range(struct.unpack('<I',f.read(4))[0]):
            n,m,count=struct.unpack('<3I',f.read(12))
            v=np.fromfile(f,'<f4',3*n).reshape(-1,3)
            faces=np.fromfile(f,'<u4',3*m).reshape(-1,3)-1
            for j in range(count):
                row=np.fromfile(f,'<f8',15)
                name=f.read(struct.unpack('<I',f.read(4))[0]).decode('utf8')
                if not any(x in name for x in ('上短杆-','限位挡板-','限位挡块-')):continue
                points=v@row[2:11].reshape(3,3)+row[11:14]
                s='L' if points[:,2].mean()<0 else 'R'
                sign=np.sign(points[:,0].mean())
                key=s+('A' if sign<0 else 'E')
                points[:,0]=sign*points[:,0]-47.5
                points[:,2]=abs(points[:,2])
                yield key,name,points[faces]

def section(tri,z):
    tri=tri[(tri[:,:,2].min(1)<z)&(tri[:,:,2].max(1)>z)]
    end=np.roll(tri,-1,axis=1)
    ix=(tri[:,:,2]<z)!=(end[:,:,2]<z)
    a,b=tri[ix],end[ix]
    v=a+(b-a)*((z-a[:,2])/(b[:,2]-a[:,2]))[:,None]
    return v[:,:2].reshape(-1,2,2)

def events(moving,stationary):
    # Rotate a vertex along its circle and intersect every fixed edge.
    v=np.unique(moving.reshape(-1,2),axis=0)
    a=stationary[:,0]
    b=stationary[:,1]-a
    r=np.sum(v*v,axis=1)
    A=(b*b).sum(1)
    B=(a*b).sum(1)
    C=(a*a).sum(1)
    disc=B**2-A*(C-r[:,None])
    i,j=np.where((disc>=0)&(A>1e-14))
    for sign in [-1,1]:
        u=(-B[j]+sign*np.sqrt(disc[i,j]))/A[j]
        keep=(u>=-1e-8)&(u<=1+1e-8)
        p=v[i[keep]]
        q=a[j[keep]]+b[j[keep]]*u[keep,None]
        yield np.degrees(np.arctan2(p[:,1]*q[:,0]-p[:,0]*q[:,1],(p*q).sum(1)))

def bounds():
    from plant import STOP_DEG
    q=np.degrees(inverse(CAD_D,CAD_ANGLE))
    groups=list(parts())
    for key in ['LA','LE','RA','RE']:
        group={k.split('/')[-1].split('-')[0]:v for g,k,v in groups if g==key}
        angle=180-q[0] if key[1]=='A' else q[2]
        sections=[]
        for z in [98.01,99.5,101.99,102.01,102.99]:
            arm=section(group['上短杆'],z)
            limits=[]
            for name in ['限位挡板','限位挡块']:
                stop=section(group[name],z)
                angles=np.concatenate([*events(arm,stop),*(-a for a in events(stop,arm))])+angle
                angles=angles[(angles>-20)&(angles<110)]
                limits.append(angles.max() if name=='限位挡板' else angles.min())
            sections.append(limits)
        lo,hi=np.array(sections).T
        pair=(max(lo),min(hi))
        print(key,'deg',np.round(pair,6))
        np.testing.assert_allclose(pair,STOP_DEG,atol=.0001)
if __name__=='__main__':bounds()
