"""Use the same link offsets and moving geometry in RViz, Nav2 TF and Gazebo."""
from xml.etree import ElementTree as ET
from .model import BASE, HERE, WHEELS, model, xyz


def generate():
    robot = ET.parse(HERE/'vendor.urdf')
    root = robot.getroot()
    root.set('name', 'rosorin_mecanum')
    root.find("joint[@name='base_joint']/origin").set('xyz', xyz(BASE))
    # Retain the vendor housing geometry without a camera or optical stream.
    root.remove(root.find("joint[@name='depth_camera']"))
    root.remove(root.find("link[@name='camera_link0']"))
    ET.SubElement(root, 'link', name='base_scan')
    joint = ET.SubElement(root, 'joint', name='scan_alias', type='fixed')
    ET.SubElement(joint,'parent',link='lidar_frame')
    ET.SubElement(joint,'child',link='base_scan')
    ET.SubElement(joint,'origin',xyz='0 0 0',rpy='0 0 0')
    sdf = ET.fromstring(model())
    for link in sdf.findall('link'):
        name = link.get('name')
        if name == 'base_link':
            node = root.find("link[@name='base_link']")
            node.clear()
            node.set('name',name)
        else:
            node = ET.SubElement(root,'link',name=name)
            wheel = name.removesuffix('_link')
            assert wheel in WHEELS
            joint = ET.SubElement(root,'joint',name=wheel+'_joint',type='continuous')
            ET.SubElement(joint,'parent',link='base_link')
            ET.SubElement(joint,'child',link=name)
            center = [float(x)-b for x,b in zip(link.findtext('pose').split(),BASE)]
            ET.SubElement(joint,'origin',xyz=xyz(center),rpy='0 0 0')
            ET.SubElement(joint,'axis',xyz='0 1 0')
        inertia = link.find('inertial')
        physical = ET.SubElement(node,'inertial')
        ET.SubElement(physical,'mass',value=inertia.findtext('mass'))
        ET.SubElement(physical,'origin',xyz=xyz(inertia.findtext('pose','0 0 0').split()[:3]))
        ET.SubElement(physical,'inertia',**{key:inertia.findtext('inertia/'+key,'0')
                      for key in ('ixx','ixy','ixz','iyy','iyz','izz')})
        visual = ET.SubElement(node,'visual')
        ET.SubElement(ET.SubElement(visual,'geometry'),'mesh',filename=link.findtext('visual/geometry/mesh/uri'))
        ET.SubElement(visual,'material',name='gray' if name=='base_link' else 'black')
        for collision in link.findall('collision'):
            shape = ET.SubElement(node,'collision',name=collision.get('name'))
            values = collision.findtext('pose').split()
            ET.SubElement(shape,'origin',xyz=xyz(values[:3]),rpy=xyz(values[3:]))
            geo = collision.find('geometry')[0]
            ET.SubElement(ET.SubElement(shape,'geometry'),geo.tag,**{v.tag:v.text for v in geo})
    ET.indent(robot)
    robot.write(HERE.parent/'rosorin.urdf',encoding='utf-8',xml_declaration=True)


if __name__=='__main__':
    generate()
