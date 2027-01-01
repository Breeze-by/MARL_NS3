"""Change the test fixture only. Neither approach receives the world geometry."""
import json
import runpy
import sys
from xml.etree import ElementTree as ET

from nav import campaign
from study.campaign03 import challenge

# Preserve the x coordinates of both mouths and the independent third mission.
# width, west start, east start
CASES={
    'offset':(.90, (-2.45,.10), (3.75,-.10)),
    'deep':(1.00, (-2.85,0.), (4.15,0.)),
    'narrow':(.82, (-2.70,0.), (3.75,0.)),
}


def adjust(out,args):
    starts=original(out,args)
    scene=ET.parse(out/'scene.world')
    floor=scene.find("world/model[@name='my_floor']")
    delta=(width-.90)/2
    for wall,sign in [('wall_004',-1),('wall_005',1),('wall_006',1)]:
        link=floor.find(f"link[@name='{wall}']")
        pose=link.find('pose')
        fields=pose.text.split()
        fields[1]=str(float(fields[1])+sign*delta/2)
        pose.text=' '.join(fields)
        for size in link.findall('*/geometry/box/size'):
            values=size.text.split()
            values[1]=str(float(values[1])-delta)
            size.text=' '.join(values)
    scene.write(out/'scene.world')
    (out/'fixture.json').write_text(json.dumps(dict(variant=variant,width_m=width,starts=starts),indent=2))
    return starts


if __name__=='__main__':
    module,variant=sys.argv[1:3]
    del sys.argv[1:3]
    width,challenge.MARKS[1],challenge.MARKS[3]=CASES[variant]
    original=campaign.setup
    campaign.setup=adjust
    runpy.run_module(module,run_name='__main__')
