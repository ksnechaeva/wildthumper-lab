"""Generate Gazebo and RViz descriptions from the same joint frames."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

BASE = Path(__file__).parent / 'models/wildthumper/model.sdf'
ZERO = '0 0 0 0 0 0'
# axis, pitch between joint centres, width, mass, angle limit, torque limit
ARM = [
    (None, .024, .082, .070, 0, 0),
    ('0 0 1', .054, .046, .055, 1.6, 1.0),
    ('0 1 0', .130, .035, .080, 1.1, 1.8),
    ('0 1 0', .115, .031, .060, 1.5, 1.0),
    ('0 0 1', .045, .026, .024, 1.8, .4),
    ('0 1 0', .043, .023, .020, 1.1, .3),
    ('0 0 1', .042, .030, .018, 2.2, .25),
]


def add(parent, tag, value=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if value is not None:
        node.text = str(value)
    return node


def attach(m):
    parent = 'top_chassis_link'
    dz = float(m.find(f"link[@name='{parent}']/collision/geometry/box/size").text.split()[2])/2
    for i, (axis, pitch, width, mass, limit, torque) in enumerate(ARM):
        name = f'arm_{i}' if i else 'arm_mount'
        child = name + '_link'
        joint = add(m, 'joint', name=name, type='revolute' if axis else 'fixed')
        add(joint, 'parent', parent)
        add(joint, 'child', child)
        add(joint, 'pose', f'0 0 {dz} 0 0 0', relative_to=parent)
        if axis:
            a = add(joint, 'axis')
            add(a, 'xyz', axis)
            lim = add(a, 'limit')
            for k, v in zip(('lower','upper','effort','velocity'), (-limit,limit,torque,1.5)):
                add(lim, k, v)
            add(add(a, 'dynamics'), 'damping', .008 if i < 4 else .001)
            ctrl = add(m, 'plugin', filename='gz-sim-joint-position-controller-system',
                       name='gz::sim::systems::JointPositionController')
            add(ctrl, 'joint_name', name)
            add(ctrl, 'topic', f'/arm/j{i}/target')
            add(ctrl, 'use_velocity_commands', 'true')
            add(ctrl, 'cmd_max', 1.25)
            add(ctrl, 'cmd_min', -1.25)
        link = add(m, 'link', name=child)
        add(link, 'pose', ZERO, relative_to=name)
        # Recess the box ends around hinges. Round visual caps cover the pivots.
        gap = (0, .009, .011, .011, .006, .006, .005)[i]
        x, y, z = width, width * (.48 if i == 6 else .85), pitch - 2*gap
        center = f'0 0 {pitch/2} 0 0 0'
        inertia = add(link, 'inertial')
        add(inertia, 'pose', center)
        add(inertia, 'mass', mass)
        tensor = add(inertia, 'inertia')
        for k, v in zip(('ixx','iyy','izz','ixy','ixz','iyz'),
                        (y*y+z*z,x*x+z*z,x*x+y*y,0,0,0)):
            add(tensor, k, mass*v/12)
        for tag in ('collision', 'visual'):
            item = add(link, tag, name=name+'_'+tag)
            add(item, 'pose', center)
            add(add(add(item, 'geometry'), 'box'), 'size', f'{x} {y} {z}')
            if tag == 'visual':
                color = '0.98 0.39 0.06 1' if i in (2,3,6) else '0.08 0.22 0.32 1'
                paint(item, color)
        if axis:
            cap = add(link, 'visual', name=name+'_pivot')
            add(add(add(cap,'geometry'),'sphere'),'radius', width*.51)
            paint(cap, '0.16 0.22 0.27 1')
        parent, dz = child, pitch


def paint(item, color):
    mat = add(item, 'material')
    add(mat, 'ambient', color)
    add(mat, 'diffuse', color)


def urdf(model):
    robot = ET.Element('robot', name='wildthumper')
    add(robot,'link',name='footprint')
    root = add(robot,'joint',name='body',type='fixed')
    add(root,'parent',link='footprint')
    add(root,'child',link='base_link')
    add(root,'origin',xyz='0 0 0.102')
    for l in model.findall('link'):
        link = add(robot,'link',name=l.get('name'))
        for v in l.findall('visual'):
            visual = add(link,'visual')
            pose = v.findtext('pose',ZERO).split()
            assert pose[3:] == ['0']*3
            add(visual,'origin',xyz=' '.join(pose[:3]))
            geo = v.find('geometry')[0]
            g = add(visual,'geometry')
            if geo.tag == 'mesh':
                uri = geo.findtext('uri').replace('model://','package://mobile_manipulator/models/')
                add(g,'mesh',filename=uri,scale=geo.findtext('scale','1 1 1'))
            elif geo.tag == 'box':
                add(g,'box',size=geo.findtext('size'))
            else:
                assert geo.tag == 'sphere'
                add(g,'sphere',radius=geo.findtext('radius'))
            color = v.findtext('material/diffuse')
            if color:
                add(add(visual,'material',name=v.get('name')),'color',rgba=color)
    for j in model.findall('joint'):
        name = j.get('name')
        kind = 'continuous' if name.endswith('_wheel_joint') else j.get('type')
        u = add(robot,'joint',type=kind,name=name)
        add(u,'parent',link=j.findtext('parent'))
        add(u,'child',link=j.findtext('child'))
        pose = j.findtext('pose',ZERO).split()
        add(u,'origin',xyz=' '.join(pose[:3]),rpy=' '.join(pose[3:]))
        if kind != 'fixed':
            add(u,'axis',xyz=j.findtext('axis/xyz'))
            if kind == 'revolute':                add(u,'limit',**{e.tag:e.text for e in j.find('axis/limit')})
    return robot


def world(m):
    sdf = ET.Element('sdf', version='1.9')
    w = add(sdf,'world',name='lab')
    physics = add(w,'physics',name='step',type='ignored')
    add(physics,'max_step_size',.001)
    add(physics,'real_time_factor',1)
    for lib, cls in [('physics','Physics'),('user-commands','UserCommands'),
                     ('scene-broadcaster','SceneBroadcaster'),('imu','Imu')]:
        add(w,'plugin',filename=f'gz-sim-{lib}-system',name='gz::sim::systems::'+cls)
    sun = add(w,'light',type='directional',name='sun')
    add(sun,'direction','-0.4 0.3 -1')
    add(sun,'diffuse','0.9 0.9 0.9 1')
    add(sun,'cast_shadows','true')
    floor = add(w,'model',name='floor')
    add(floor,'static','true')
    link = add(floor,'link',name='ground')
    for tag in ('visual','collision'):
        item = add(link,tag,name='surface_'+tag)
        add(item,'pose','0 0 -0.05 0 0 0')
        add(add(add(item,'geometry'),'box'),'size','100 100 0.1')
        if tag == 'visual':
            paint(item,'0.62 0.67 0.69 1')
    for i in range(-10,31):
        for side in (-1,1):
            line = add(link,'visual',name=f'mark_{i}_{side}')
            add(line,'pose',f'{i*.5} {side*.42} 0.0005 0 0 0')
            add(add(add(line,'geometry'),'box'),'size','0.045 0.24 0.001')
            paint(line,'0.08 0.23 0.32 1')
    add(m,'pose','0 0 0.103 0 0 0')
    w.append(m)
    return sdf


def generate(out):
    out.mkdir(exist_ok=True,parents=True)
    m = ET.parse(BASE).find('model')
    save(world(m),out/'base.sdf')
    m.remove(m.find('pose'))
    m.find("plugin[@name='gz::sim::systems::JointStatePublisher']/topic").text = '/joint_states'
    # The source IMU has a locked revolute joint. Publish its fixed TF once.
    imu = m.find("joint[child='imu_link']")
    imu.set('type','fixed')
    imu.remove(imu.find('axis'))
    attach(m)
    save(urdf(m),out/'robot.urdf')
    save(world(m),out/'lab.sdf')


def save(root,path):
    ET.indent(root)
    ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)


if __name__ == '__main__':
    generate(Path(sys.argv[1]))
