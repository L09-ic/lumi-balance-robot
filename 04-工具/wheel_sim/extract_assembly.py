"""One-time offline refresh of the saved SolidWorks assembly, requires pywin32."""
from pathlib import Path
from collections import defaultdict
import struct
import numpy as np

ROOT=Path(__file__).resolve().parent
SOURCE=ROOT.parents[1]/'结构建模'/'总装.SLDASM'

def extract():
    import win32com.client as wc
    import pythoncom
    def value(obj,name):
        item=getattr(obj,name)
        return item() if hasattr(item,'__func__') else item
    sw=wc.DispatchEx('SldWorks.Application')
    if sw.Visible or value(sw,'GetDocumentCount'):
        raise RuntimeError('Use a separate empty SolidWorks instance')
    doc=None
    try:
        err,warn=[wc.VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0) for _ in range(2)]
        doc=sw.OpenDoc6(str(SOURCE),2,3,'',err,warn) # silent and read-only
        if not doc or err.value:raise IOError((err.value,warn.value))
        parts={c.Name2:c for c in doc.GetComponents(False)}
        parents={k.rsplit('/',1)[0] for k in parts if '/' in k}
        hidden={k for k,c in parts.items() if not value(c,'GetSuppression') or c.Visible==0}
        table,keys,data={},{},{}
        for name,c in parts.items():
            if name in parents or any(name==h or name.startswith(h+'/') for h in hidden):continue
            key=(value(c,'GetPathName') or name,c.ReferencedConfiguration)
            if key not in keys:
                uid=str(len(keys))
                keys[key]=uid
                tri=c.GetTessTriangles(True)
                if not tri:
                    md=value(c,'GetModelDoc2')
                    if md:tri=md.GetTessTriangles(True)
                data[uid]=np.asarray(tri,dtype=np.float32).reshape(-1,3)
            table[name]=(keys[key],list(c.Transform2.ArrayData))
        return table,data
    finally:
        if doc:sw.CloseDoc(value(doc,'GetTitle'))
        if not sw.Visible:value(sw,'ExitApp')

def classify(k,center):
    name=k.split('/')[-1]
    x,y,z=center
    if k.startswith('底盘装配'):
        color=1
        if any(a in name for a in ['螺','杯头','角码','铝长条']):color=6
        elif '玻璃片' in name:color=10
        elif '反光杯' in name or '灯珠' in name:color=2
        elif '探照灯' in k or '碳' in name or '惰轮' in name:color=8
        elif 'DM_J4310' in k or '电机' in name or '滑环' in name:color=3
        elif '电池' in name or '滑槽' in name:color=7
        elif '驱动' in k or '调试板' in k or '电源板' in k:color=5
        elif '指示灯固定板' in name:color=9
        return 1,color,0
    # CAD Z points to the robot's right. Group numbers match cad_view.
    right=z>0
    host,inner=(4,3) if right else (3,4)
    if '上短杆' in name:return (2 if x<0 else 5),4,int(right)
    if '推力轴承' in name or '塞达' in name or 'WNCU-M4' in name:
        return (2 if x<0 else 5),6,int(right)
    if '136包胶' in name:return 6,8,int(right)
    if '轮毂外侧' in name:return 6,6,int(right)
    if 'M3小杯头' in name or 'M4小杯头' in name:return 6,3,int(right)
    if '/DM-S3519' in k:return host,(9 if 'MOTOR' in name else 3),int(right)
    if '减速箱' in k:
        output=any(a in name for a in ['上盖','下盖','圆柱齿轮','防尘盖','M3x14']) or ('小头杯' in name and abs(z)>140)
        # Internal gears are visual only, no independent planetary DOFs.
        color=2 if '齿轮' in name else 3 if '防尘盖' in name else 6 if output else 7
        return (6 if output else host),color,int(right)
    if any(a in name for a in ['体测','体侧','M3-L30','M3-L14','WNCU-M3','上海冠临']):
        return inner,(5 if '长杆' in name else 6),int(right)
    return host,(5 if '轮侧长杆' in name else 6),int(right)

def compact(xyz,name):
    # Weld identical vertices. Cluster only dense internal details and fasteners.
    n=len(xyz)//3
    pitch=.0001
    if '螺' in name or '杯头' in name or '推力轴承' in name:pitch=.46
    elif 'DM_J4310' in name or '驱动' in name or '调试板' in name or '电源板' in name:pitch=.65
    elif n>25000:pitch=.56
    xyz=xyz*1000
    cells=np.round((xyz-xyz.min(0))/pitch).astype(np.int32)
    _,v,f=np.unique(cells,axis=0,return_index=True,return_inverse=True)
    f=f.reshape(-1,3)
    f=f[(f[:,0]!=f[:,1])&(f[:,0]!=f[:,2])&(f[:,1]!=f[:,2])]
    if not len(f):
        return xyz,np.arange(len(xyz)).reshape(-1,3)
    return xyz[v],f

def write(table,data,dest):
    hips=[np.array(t[9:12])*1000 for k,(uid,t) in table.items() if '/上短杆-' in k]
    assert len(hips)==4
    origin=np.mean(hips,axis=0)
    axes=np.loadtxt(ROOT/'cad_axes.csv',delimiter=',',skiprows=1)
    groups=defaultdict(list)
    empty=[]
    for k,(i,t) in sorted(table.items()):
        if not len(data[i]):
            empty.append(k)
            continue
        r=np.array(t[:9]).reshape(3,3)
        shift=np.array(t[9:12])*1000-origin
        assert abs(t[12]-1)<1e-6 and abs(np.linalg.det(r)-1)<1e-6
        bounds=data[i]@r*1000+shift
        lo,hi=bounds.min(0),bounds.max(0)
        center=(lo+hi)/2
        if '136包胶' in k:
            assert np.linalg.norm(center[:2]-axes[2])<.01 and abs(abs(center[2])-133)<.01
        if '/上短杆-' in k:assert np.min(np.linalg.norm(axes[[0,4]]-shift[:2],axis=1))<.01
        assert np.max(np.abs([lo,hi]))<300, k
        group,palette,side=classify(k,center)
        groups[i].append((k,[group,palette,*r.ravel(),*shift,side]))
    missing=[k for k in empty if 'Silkscreen' not in k]
    if missing:raise ValueError(missing)
    names=[k for rows in groups.values() for k,_ in rows]
    for item in ['前板-','后板-','电池滑盖','喵板上壳','喵板下壳','电池上盖板','探照灯外壳','/DM-S3519','减速箱']:
        assert any(item in k for k in names),item
    total=0
    with dest.open('wb') as out:
        out.write(struct.pack('<I',len(groups)))
        for i,rows in groups.items():
            verts,faces=compact(data[i],rows[0][0])
            total+=len(rows)*len(faces)
            out.write(struct.pack('<3I',len(verts),len(faces),len(rows)))
            verts.astype('<f4').tofile(out)
            (faces+1).astype('<u4').tofile(out)
            for name,row in rows:
                np.asarray(row,dtype='<f8').tofile(out)
                encoded=name.encode('utf8')
                out.write(struct.pack('<I',len(encoded))+encoded)
    print('instances',len(names),'empty silkscreens',len(empty),'triangles',total,'origin',origin)

if __name__=='__main__':
    write(*extract(),ROOT/'assembly.cache')
