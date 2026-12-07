#!/usr/bin/env python3
"""Derive a ground vehicle from the CAD export; all surrogate geometry is explicit."""
from pathlib import Path
import math
import xml.etree.ElementTree as E
p = Path(__file__).resolve().parents[1]
root = E.parse(p.parents[1] / 'Model-7/urdf/Model-7.urdf').getroot()
root.set('name', 'model7')
def el(parent, tag, text=None, **attrs):
    e = E.SubElement(parent, tag, {k: str(v) for k,v in attrs.items()})
    if text is not None: e.text = str(text)
    return e

def inertia(link, mass, center, diagonal):
    old = link.find('inertial')
    if old is not None: link.remove(old)
    i=el(link,'inertial');el(i,'origin',xyz=center,rpy='0 0 0');el(i,'mass',value=mass)
    el(i,'inertia',ixx=diagonal[0],iyy=diagonal[1],izz=diagonal[2],ixy=0,ixz=0,iyz=0)

for link in root.findall('link'):
    name=link.get('name')
    for c in link.findall('collision'): link.remove(c)
    for m in link.findall('./visual/material'): m.set('name', name+'_material')
    for mesh in link.iter('mesh'):
        mesh.set('filename', mesh.get('filename').replace('package://Model-7/','package://model7_sim/'))
    if 'wheel' in name:
        # Keep the original CAD visual and its local Z axle. Only simplify contact.
        c=el(link,'collision');el(c,'origin',xyz='0 0 0',rpy='0 0 0')
        el(el(c,'geometry'),'cylinder',radius=.065,length=.03)
        # Preserve CAD mass, COM and inertia in the unchanged link frame.
    else:
        c=el(link,'collision')
        xyz='0 0 0.0335' if name=='body' else ('0 0.062 0.04' if name=='left_arm' else '0 -0.062 0.04')
        el(c,'origin',xyz=xyz,rpy='0 0 0')
        el(el(c,'geometry'),'box',size='.194 .124 .067' if name=='body' else '.40 .12 .035')
    g=el(root,'gazebo',reference=name)
    el(g,'material','Gazebo/DarkGrey' if 'arm' in name else 'Gazebo/White')
    el(g,'mu1',.8 if 'wheel' in name else .4);el(g,'mu2',.8 if 'wheel' in name else .4)
    el(g,'kp',100000);el(g,'kd',10);el(g,'minDepth',.001);el(g,'maxVel',.1)
    if 'wheel' in name: el(g,'slip1',.02);el(g,'slip2',.02)
for joint in root.findall('joint'):
    name=joint.get('name');limit=joint.find('limit')
    if 'arm' in name:
        joint.find('axis').set('xyz','-1 0 0' if name.startswith('left') else '1 0 0')
        limit.attrib.update(lower='0',upper=str(math.pi/2),effort='3',velocity='.35')
        el(joint,'dynamics',damping='.1',friction='.01')
    else:
        # Mirrored fold rotations map these local axles onto world +Y at 90 deg.
        # Only the scalar joint direction changes; no mesh or mounting rotation.
        joint.find('axis').set('xyz','0 0 1' if name.startswith('left') else '0 0 -1')
        limit.attrib.update(effort='1',velocity='20')
        el(joint,'dynamics',damping='.001',friction='0')
el(root,'link',name='base_link')
j=el(root,'joint',name='base_to_body',type='fixed');el(j,'parent',link='base_link');el(j,'child',link='body');el(j,'origin',xyz='0 0 0',rpy='0 0 0')
g=el(root,'gazebo')
def plugin(name,filename):
    q=el(g,'plugin',name=name,filename=filename);r=el(q,'ros');el(r,'namespace','/model7');return q,r
q,r=plugin('model7_fold_controller','libmodel7_fold_controller.so')
q,r=plugin('model7_drive','libgazebo_ros_diff_drive.so');el(r,'remapping','cmd_vel:=drive_cmd')
for k,v in [('num_wheel_pairs',2),('update_rate',50),('max_wheel_torque',1),('max_wheel_acceleration',1),('publish_odom','true'),('publish_odom_tf','true'),('publish_wheel_tf','false'),('odometry_source',1),('odometry_frame','model7/odom'),('robot_base_frame','model7/base_link')]:el(q,k,v)
for end in ('front','rear'):
    el(q,'left_joint',f'left_{end}_joint');el(q,'right_joint',f'right_{end}_joint');el(q,'wheel_separation',.17446 if end=='front' else .17432);el(q,'wheel_diameter',.13)
q,r=plugin('model7_joint_states','libgazebo_ros_joint_state_publisher.so');el(q,'update_rate',50)
for j in root.findall('joint'):
    if j.get('type')!='fixed':el(q,'joint_name',j.get('name'))
E.indent(root)
E.ElementTree(root).write(p/'urdf/model7.urdf',encoding='utf-8',xml_declaration=False)
