#!/usr/bin/env python3
"""Generate a static Gazebo preview without changing the CAD export."""
from pathlib import Path
import xml.etree.ElementTree as ET

here = Path(__file__).resolve().parent
model = here.parent
root = ET.parse(model / 'urdf/Model-7.urdf').getroot()
root.set('name', 'model7_preview')
for mesh in root.iter('mesh'):
    original = mesh.get('filename')
    prefix = 'package://Model-7/'
    if not original.startswith(prefix):
        raise ValueError(f'Unexpected mesh URI: {original}')
    path = model / original[len(prefix):]
    if not path.is_file():
        raise FileNotFoundError(path)
    mesh.set('filename', path.as_uri())
for index, material in enumerate(root.findall('./link/visual/material')):
    material.set('name', f'preview_material_{index}')
# Freeze all joints only in this generated preview; original URDF remains intact.
for joint in root.findall('joint'):
    joint.set('type', 'fixed')
    for tag in ('axis', 'limit', 'dynamics'):
        for element in joint.findall(tag):
            joint.remove(element)
gazebo = ET.SubElement(root, 'gazebo')
ET.SubElement(gazebo, 'static').text = 'true'
for link in root.findall('link'):
    gazebo = ET.SubElement(root, 'gazebo', reference=link.get('name'))
    ET.SubElement(gazebo, 'material').text = 'Gazebo/Grey' if 'arm' in link.get('name') else 'Gazebo/White'
ET.indent(root)
output = here / 'model7_preview.urdf'
# spawn_entity.py passes Unicode text to lxml, which rejects encoding declarations.
ET.ElementTree(root).write(output, encoding='utf-8', xml_declaration=False)
print(output)
