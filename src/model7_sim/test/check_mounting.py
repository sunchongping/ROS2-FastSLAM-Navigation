#!/usr/bin/env python3
"""Regression: keep original mounting; fold alone puts the wheel axles sideways."""
from pathlib import Path
import math
import xml.etree.ElementTree as E
p=Path(__file__).resolve().parents[1]
original=E.parse(p.parents[1]/'Model-7/urdf/Model-7.urdf').getroot()
model=E.parse(p/'urdf/model7.urdf').getroot()
for joint in original.findall('joint'):
    name=joint.get('name');current=model.find(f"joint[@name='{name}']")
    assert current.find('origin').attrib==joint.find('origin').attrib,name+' mounting moved'
    assert current.find('parent').attrib==joint.find('parent').attrib
    assert current.find('child').attrib==joint.find('child').attrib
for link in original.findall('link'):
    current=model.find(f"link[@name='{link.get('name')}']")
    assert current.find('visual/origin').attrib==link.find('visual/origin').attrib
    assert current.find('visual/geometry/mesh').get('filename').split('/')[-1]==link.find('visual/geometry/mesh').get('filename').split('/')[-1]
    assert E.tostring(current.find('inertial')).strip().replace(b' ',b'').replace(b'\n',b'')==E.tostring(link.find('inertial')).strip().replace(b' ',b'').replace(b'\n',b'')
for side,fold_sign in [('left',-1),('right',1)]:
    arm=model.find(f"joint[@name='{side}_arm_joint']")
    assert arm.find('axis').get('xyz')==f'{fold_sign} 0 0'
    assert abs(float(arm.find('limit').get('upper'))-math.pi/2)<1e-9
    for end in ['front','rear']:
        j=model.find(f"joint[@name='{side}_{end}_joint']")
        axis=list(map(float,j.find('axis').get('xyz').split()))
        assert axis[:2]==[0.,0.], 'wheel must retain local Z axle'
        # R_x(+/-90) * local axle must be +Y for forward wheel commands.
        assert abs(-fold_sign*axis[2]-1)<1e-9
print('PASS: CAD mesh, inertia and all mounting origins preserved; 90 degree fold maps wheel axes to +Y.')
