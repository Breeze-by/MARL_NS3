"""Perturb the physical start only. The deployed calibration remains nominal."""
import json
import math
import random
from xml.etree import ElementTree as ET


def apply(out,args):
    rng=random.Random(args.seed)
    scene=ET.parse(out/'scene.world')
    record={}
    for i in range(1,4):
        node=scene.find(f"world/model[@name='tb{i}']/pose")
        pose=list(map(float,node.text.split()))
        # Translation magnitude of 4 cm in an unknown direction and +/- 1 deg.
        a=rng.uniform(-math.pi,math.pi)
        delta=[.04*math.cos(a),.04*math.sin(a),rng.choice([-1,1])*math.pi/180]
        before=list(pose)
        for k,d in zip([0,1,5],delta):
            pose[k]+=d
        node.text=' '.join(map(str,pose))
        record[i]=dict(nominal=before,actual=pose,delta=delta)
    scene.write(out/'scene.world')
    (out/'offset.json').write_text(json.dumps(record,indent=2))
