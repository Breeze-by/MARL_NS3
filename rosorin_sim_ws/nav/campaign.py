"""Simulation plant and post-stop evidence for the integrated deployment batch."""
import json
import os
from pathlib import Path
from xml.etree import ElementTree as ET
from drive.model import model
from nav.scenes import scene, world


def setup(out,args):
    case=args.map+'1f1a2'
    args.deskew=os.getenv('ROSORIN_FLEET_STOP')=='1'
    cfg=scene(case)
    starts={i:(r['x'],r['y']) for i,r in enumerate(cfg['robots'],1)}
    if any(r['yaw'] for r in cfg['robots']):
        raise ValueError('Static translation registration requires aligned axes')
    root=ET.fromstring(world(case,args.rate,out/'pace.csv',args.rate==1,os.getpid()))
    arena=root.find('world')
    ET.SubElement(arena.find("plugin[@name='rosorin_pace']"),'fleet').text='true'
    if getattr(args,'refresh',False):
        ET.SubElement(arena.find("plugin[@name='rosorin_pace']"),'bounded_lag').text='true'
    arena.remove(arena.find("model[@name='tb1']"))
    for i,(x,y) in starts.items():
        car=ET.fromstring(model(f'tb{i}',pose=f'{x} {y} 0.01 0 0 0',use_ekf=True))
        from nav.control.ms200_sector import apply
        apply(car.find(".//sensor[@name='ms200']"),args.seed)
        driver=car.find("plugin[@name='rosorin_drive']")
        driver.set('filename','/media/drive/parking-build/build/librosorin_drive.so')
        driver.find('command_topic').text='guarded_cmd_vel'
        arena.append(car)
    ET.SubElement(ET.SubElement(arena,'plugin',name='state',
                  filename='libgazebo_ros_state.so'),'update_rate').text='50'
    ET.ElementTree(root).write(out/'scene.world')
    (out/'order.json').write_text(json.dumps(dict(case=case,starts=starts,**vars(args)),indent=2))
    return starts


def request_stop():
    fd=os.open(f'/tmp/waffle-stop-{os.getpid()}.fifo',os.O_WRONLY|os.O_NONBLOCK)
    try:
        os.write(fd,b'S')
    finally:
        os.close(fd)


class Capture:
    """Write-only archive, populated only on radio delivery. No reference inputs."""
    def __init__(self,folder):
        import gzip
        self.file=gzip.open(folder/'maps.jsonl.gz','xt',compresslevel=1)

    def put(self,now,i,msg):
        self.file.write(json.dumps([now,i,msg],separators=(',',':'))+'\n')

    def close(self):
        self.file.close()
