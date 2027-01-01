"""Export a closed fleet snapshot, outside its input directory.
./ros.sh python3 -B -m study.deploy05.save_map sil-w1 [--dest /media/study/deploy05/maps/sil-w1]
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from nav.fleet_frontier import merge

HERE=Path(__file__).resolve().parent


def preview(grid,name,status,summary,res):
    # OccupancyGrid starts at the bottom left. The input is already flipped
    # to the top-left image convention used by the exported PGM.
    colors=((67,49,31),(245,248,249),(190,177,166))  # BGR
    image=np.full((*grid.shape,3),colors[2],np.uint8)
    image[grid==0]=colors[1]
    image[grid==100]=colors[0]
    scale=max(1,min(5,1080//grid.shape[1],820//grid.shape[0]))
    image=cv2.resize(image,None,fx=scale,fy=scale,interpolation=cv2.INTER_NEAREST)
    h,w=image.shape[:2]
    width=max(900,w+64)
    canvas=np.full((h+206,width,3),255,np.uint8)
    left=(width-w)//2
    canvas[120:120+h,left:left+w]=image
    ink=(61,45,24)
    def text(line,x,y,size,color=ink):
        cv2.putText(canvas,line,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,color,1,cv2.LINE_AA)
    text('ROSORIN   /   '+name,32,39,.85)
    text(status,32,76,.68,(86,116,15) if status=='MAP QUALITY PASSED' else (25,41,191))
    text(summary,32,102,.50)
    for i,label in enumerate(('Occupied','Free','Unknown')):
        x=32+150*i
        cv2.rectangle(canvas,(x,h+153),(x+22,h+175),colors[i],-1)
        cv2.rectangle(canvas,(x,h+153),(x+22,h+175),ink,1)
        text(label,x+32,h+171,.56)
    right=width-32
    bar=round(scale/res)
    cv2.line(canvas,(right-bar,h+166),(right,h+166),ink,3)
    for x in (right-bar,right):
        cv2.line(canvas,(x,h+159),(x,h+173),ink,2)
    text('1 m',right-bar-52,h+172,.56)
    return canvas


def save_map(folder,dest):
    folder=Path(folder).resolve()
    dest=Path(dest).resolve()
    if dest.is_relative_to(folder):
        raise ValueError('Choose a new destination outside the trial')
    if not (folder/'exit.json').is_file():
        raise ValueError('No process closure record')
    saved=json.loads((folder/'received.json').read_text())
    starts={int(i):v for i,v in saved['starts'].items()}
    grids={int(i):v for i,v in saved['grids'].items()}
    if grids.keys()!=starts.keys() or set(starts)!={1,2,3} or len({g['res'] for g in grids.values()})!=1:
        raise ValueError('Need all three received SLAM grids and their starting poses')
    cells,_,origin,res=merge(grids,starts)
    if not np.isin(cells,[-1,0,100]).all():
        raise ValueError('Expected trinary maps')
    status='MAP QUALITY UNVERIFIED'
    summary='No matching terminal quality evidence'
    evidence=folder/'coverage.json'
    if evidence.exists():
        report=json.loads(evidence.read_text())
        stamps={str(i):m['stamp'] for i,m in grids.items()}
        if report['curve'] and report['curve'][-1]['source_ns']==stamps:
            last=report['curve'][-1]
            status='MAP QUALITY PASSED' if last['map_quality_valid'] else 'MAP QUALITY FAILED'
            complete='PASS' if report['full_quality'] else 'FAIL'
            age=max((report['end_ns']-t)/1e9 for t in stamps.values())
            summary=f'All frames: {complete}    |    Oldest source: {age:.2f} s    |    End: {report["reason"]}'
    image=np.flipud(cells)
    pgm=np.where(image==0,254,np.where(image==100,0,205)).astype(np.uint8)
    config=dict(image='map.pgm',mode='trinary',resolution=float(res),origin=[*map(float,origin),0.],
                negate=0,occupied_thresh=.65,free_thresh=.196)
    dest.mkdir(parents=True)
    if not cv2.imwrite(str(dest/'map.pgm'),pgm):
        raise OSError('Cannot save map.pgm')
    (dest/'map.yaml').write_text(f'# {folder.name}   {status}\n# {summary}\n'+yaml.safe_dump(config,sort_keys=False))
    if not cv2.imwrite(str(dest/'preview.png'),preview(image,folder.name,status,summary,res)):
        raise OSError('Cannot save preview.png')
    print(folder.name,status,summary,dest,flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('name')
    parser.add_argument('--dest',type=Path)
    args=parser.parse_args()
    folder=HERE/args.name
    save_map(folder,args.dest or HERE/'maps'/folder.name)
