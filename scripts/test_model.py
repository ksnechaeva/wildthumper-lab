"""Offline geometry and integration checks. Run with Python 3.9+ and NumPy."""
import math
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET
import numpy as np

pkg = Path(__file__).resolve().parents[1]/'src/mobile_manipulator'
sys.path[:0] = [str(pkg),str(pkg/'scripts')]
from generate import generate, BASE
from arm import POSES, NAMES, interpolate

with tempfile.TemporaryDirectory() as td:
    generate(Path(td))
    robot = ET.parse(Path(td)/'robot.urdf').getroot()
    model = ET.parse(Path(td)/'lab.sdf').find("world/model[@name='wildthumper']")
    original = ET.parse(BASE).find('model')
    assert ET.parse(Path(td)/'base.sdf').find("world/model[@name='wildthumper']") is not None

def vec(s):
    return np.fromstring(s,sep=' ')

def index(root,tag):
    seq = root.findall(tag)
    mapping = {e.get('name'):e for e in seq}
    assert len(mapping)==len(seq)
    return mapping

links = index(model,'link')
joints = index(model,'joint')
u = index(robot,'joint')
assert set(u)==set(joints)|{'body'}
assert set(index(robot,'link'))==set(links)|{'footprint'}
assert len(joints)+1==len(links)
visited = {'base_link'}
points = {'base_link':np.zeros(3)}
mass = {}
for k,j in joints.items():
    parent, child = j.findtext('parent'), j.findtext('child')
    assert parent in visited and child not in visited
    visited.add(child)
    assert u[k].find('child').get('link')==child and u[k].find('parent').get('link')==parent
    xyz = vec(u[k].find('origin').get('xyz'))
    if j.find('pose') is not None:
        assert j.find('pose').get('relative_to')==parent
        assert np.allclose(xyz,vec(j.findtext('pose'))[:3])
        assert links[child].find('pose').get('relative_to')==k
        assert not vec(links[child].findtext('pose')).any()
    if j.get('type')!='fixed':
        assert u[k].find('axis').get('xyz')==j.findtext('axis/xyz')
    points[child]=points[parent]+xyz
assert visited==set(links)
for k,l in links.items():
    mass[k]=float(l.findtext('inertial/mass'))
    assert mass[k]>0
    inertia=l.find('inertial/inertia')
    eig=np.linalg.eigvalsh([[float(inertia.findtext('i'+''.join(sorted((a,b))))) for a in 'xyz'] for b in 'xyz'])
    assert min(eig)>0 and max(eig)<=sum(eig[:2])+1e-12, (k,eig)
    points[k]+=vec(l.findtext('inertial/pose'))[:3]
for mesh in robot.findall('.//mesh'):
    assert (pkg/mesh.get('filename').split('mobile_manipulator/')[1]).is_file()
ap="plugin[@name='ArduPilotPlugin']"
def signature(e):
    return e.tag,e.attrib,(e.text or '').strip(),[signature(c) for c in e]
assert signature(original.find(ap))==signature(model.find(ap))
assert len(model.findall(ap+'/control'))==6
assert len(model.findall("plugin[@name='gz::sim::systems::JointStatePublisher']"))==1
assert {c.findtext('topic') for c in model.findall("plugin[@name='gz::sim::systems::JointPositionController']")}=={f'/arm/j{i}/target' for i in range(1,7)}
assert joints['arm_mount'].get('type')=='fixed'
assert joints['arm_mount'].findtext('parent')=='top_chassis_link'
assert math.isclose(points['arm_mount_link'][2]-.012,.027)
print(len(links),'links,',len(joints),'joints, mass',sum(mass.values()),'kg')

def rotation(axis,q):
    x,y,z=axis
    a=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+np.sin(q)*a+(1-np.cos(q))*a@a

def overlap(first,second):
    p,r,a=first
    q,s,b=second
    axes=np.vstack([r.T,s.T,np.cross(r.T[:,None,:],s.T).reshape(-1,3)])
    axes=axes[np.linalg.norm(axes,axis=1)>1e-8]
    return np.all(abs(axes@(p-q)) < abs(axes@r)@a+abs(axes@s)@b-1e-9)

max_xy=np.zeros(2)
min_height=1
for start,end in zip(POSES,POSES[1:]):
    for t in np.linspace(0,1,101):
        p=np.array([0.,0.,.0145])
        r=np.eye(3)
        boxes=[]
        for k,q in zip(['arm_mount']+NAMES,(0,)+interpolate(start,end,t)):
            j=joints[k]
            p=p+r@vec(j.findtext('pose'))[:3]
            if j.get('type')=='revolute':
                assert abs(q)<float(j.findtext('axis/limit/upper'))
                r=r@rotation(vec(j.findtext('axis/xyz')),q)
            name=j.findtext('child')
            col=links[name].find('collision')
            center=p+r@vec(col.findtext('pose'))[:3]
            half=vec(col.findtext('geometry/box/size'))/2
            points[name]=center
            box=center,r,half
            assert not any(overlap(box,other) for other in boxes),(k,t,start)
            boxes.append(box)
            if k!='arm_mount':
                min_height=min(min_height,center[2]-abs(r[2])@half)
        com=sum(points[k]*v for k,v in mass.items())/sum(mass.values())
        max_xy=np.maximum(max_xy,abs(com[:2]))
assert min_height>.04 and np.all(max_xy<[.15,.12])
print('505 poses, max |CoM xy| (m)',max_xy,'min moving box z (m)',min_height)
