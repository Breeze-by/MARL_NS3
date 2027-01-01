"""Offline Gazebo trajectory replay. Run with host /usr/bin/python3."""
import argparse
import csv
import subprocess
import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import vtk
from vtk.util.numpy_support import vtk_to_numpy
from scene import scene_info

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO
COLORS = ['#007867', '#bf5012', '#5346c6']
W, H = 1440, 900
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-'
INK = '#14334a'
SOFT = '#4b6478'
BLUE = '#eff4f6'
WALL_HEIGHT = .23


def rgb(color):
    return tuple(c/255 for c in bytes.fromhex(color[1:]))


def actor(renderer, src, color):
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(src.GetOutputPort())
    item = vtk.vtkActor()
    item.SetMapper(mapper)
    item.GetProperty().SetColor(*rgb(color))
    item.GetProperty().SetAmbient(.31)
    item.GetProperty().SetDiffuse(.67)
    renderer.AddActor(item)
    return item


def viewport(window, x1, y1, x2, y2, target, delta, scale, bg):
    ren = vtk.vtkRenderer()
    ren.SetViewport(x1/W, 1-y2/H, x2/W, 1-y1/H)
    ren.SetBackground(*rgb(bg))
    window.AddRenderer(ren)
    cam = ren.GetActiveCamera()
    cam.SetParallelProjection(True)
    cam.SetParallelScale(scale)
    cam.SetFocalPoint(*target)
    cam.SetPosition(*(np.add(target, delta)))
    cam.SetViewUp(0, 0, 1)
    return ren


def room(ren, links, bounds):
    x, y, w, h = bounds
    # Truncate vertical dimensions for visibility. XY wall extents are unmodified.
    for a, b, z, dx, dy, dz, yaw, color in [
        (x, y, -.1, w, h, .2, 0, '#f6fbff'),
        *((a, b, WALL_HEIGHT/2, u, v, WALL_HEIGHT, yaw, '#9fb7c9') for a, b, u, v, yaw in links)]:
        box = vtk.vtkCubeSource()
        box.SetXLength(dx)
        box.SetYLength(dy)
        box.SetZLength(dz)
        wall = actor(ren, box, color)
        wall.SetOrientation(0, 0, np.degrees(yaw))
        wall.SetPosition(a, b, z)


def car(ren, mesh, color):
    body = actor(ren, mesh, color)
    ring = vtk.vtkDiskSource()
    ring.SetInnerRadius(.168)
    ring.SetOuterRadius(.202)
    ring.SetCircumferentialResolution(48)
    halo = actor(ren, ring, color)
    path = vtk.vtkPolyLineSource()
    line = actor(ren, path, color)
    line.GetProperty().SetLineWidth(5)
    return body, halo, path


def geometry(world):
    links = []
    for link in ET.parse(world).findall('./world/model/link[pose]'):
        x,y,_,_,_,yaw = map(float, link.findtext('pose').split())
        w,h,_ = map(float, link.findtext('collision/geometry/box/size').split())
        links.append((x,y,w,h,yaw))
    x,y,w,h,yaw = np.array(links).T
    c, s = np.abs(np.cos(yaw)), np.abs(np.sin(yaw))
    dx, dy = (w*c+h*s)/2, (w*s+h*c)/2
    low = np.array([min(x-dx), min(y-dy)])
    high = np.array([max(x+dx), max(y+dy)])
    return links, [*(low+high)/2, *(high-low)]


def load(folder, case):
    scene = json.loads((folder/'scenes'/f'{case}.json').read_text())
    links, bounds = geometry(REPO/scene['world_relative_phase'])
    with (folder/case/'trajectories.csv').open() as f:
        rows = list(csv.DictReader(f))
    # Pose samples are for post-run display only. Use observed quaternions
    # rather than integrating sampled yaw rates when they are available.
    angles = {r['name']: [] for r in scene['robots']}
    trace = folder/'observe'/f'{case}.jsonl'
    if trace.exists():
        with trace.open('rb') as stream:
            for line in stream:
                if not line.startswith(b'{"kind":"model_states",'):
                    continue
                entry = json.loads(line)
                if entry['clock_sim_ns'] is None:
                    continue
                for name, samples in angles.items():
                    if name in entry['models']:
                        a,b,c,d = entry['models'][name]['orientation']
                        samples.append((entry['clock_sim_ns']/1e9,np.arctan2(2*(d*c+a*b),1-2*(b*b+c*c))))
    tracks = []
    for r in scene['robots']:
        t,x,y,w = np.array([[float(a[k]) for k in ('sim_s','x','y','angular_z')]
                            for a in rows if a['robot']==r['name']]).T
        # CSV records angular velocity, not yaw. Integrate for display only.
        yaw = r['yaw'] + np.r_[0, np.cumsum(np.diff(t)*(w[1:]+w[:-1])/2)]
        if angles[r['name']]:
            stamps,rotations = np.array(angles[r['name']]).T
            yaw = np.interp(t,stamps,np.unwrap(rotations))
        tracks.append((t,x,y,np.degrees(yaw)))
    return links, bounds, tracks


def central_maps(task, bounds):
    archive = HERE/f'{task}-maps.npz'
    subprocess.run([str(HERE.parent/'ros.sh'), 'python3','view/central.py',task,
                    '/media/view/'+archive.name],check=True)
    x,y,w,h = bounds
    scale = min(366/w,280/h)
    with np.load(archive) as data:
        times, scores = data['times'], data['scores']
        tiles = []
        for i, ((ox,oy),r) in enumerate(zip(data['origins'],data['resolutions'])):
            grid = data[f'grid{i}']
            pixels = np.flipud(np.where(grid<0,0,np.where(grid==0,1,2))).astype('uint8')
            raster = Image.fromarray(pixels)
            raster.putpalette([205,218,228, 255,255,255, 27,55,75])
            tile = Image.new('RGB',(382,296),'#cddae4')
            width, height = round(raster.width*r*scale),round(raster.height*r*scale)
            tile.paste(raster.resize((width,height),Image.NEAREST),
                       (round(191+(ox-x)*scale),round(148+(y-oy)*scale)-height))
            tiles.append(tile)
    return times, scores, tiles


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('task')
    parser.add_argument('--maps',action='store_true',help='Show synchronized central receipts and coverage')
    parser.add_argument('--case', help='Optional check against the case in plan.json')
    parser.add_argument('--still', type=float, help='save one frame at this simulation second')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    folder = REPO/'local-runs'/args.task
    case, title, rosorin = scene_info(folder)
    if not rosorin or (args.case and args.case != case):
        parser.error('Expected a ROSOrin order matching the selected case')
    links, bounds, tracks = load(folder, case)
    result = json.loads((folder/case/'result.json').read_text())
    timeout = 'actual_clock_progress_wall_timeout' in (result.get('error') or '')
    if timeout:
        halt_time = result['autonomy_start_sim'] + result['sim_elapsed']
    speed = 1 if timeout else 4
    begin = max(19., max(t[0] for t,*_ in tracks))
    end = min(t[-1] for t,*_ in tracks)
    if args.maps:
        times,scores,tiles = central_maps(args.task,bounds)
    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(True)
    window.SetSize(W,H)
    window.SetMultiSamples(0)
    back = vtk.vtkRenderer()
    back.SetBackground(*rgb(BLUE))
    window.AddRenderer(back)
    x,y,w,h = bounds
    # Fit the projected wall tops and floor with a 5% margin in both dimensions.
    scale = .525 * max((2*h+WALL_HEIGHT)/np.sqrt(5), w*(840-95)/1024)
    ren = viewport(window,0,95,1024,840,(x,y,WALL_HEIGHT/2),(0,-8,16),scale, BLUE)
    room(ren, links, bounds)
    mesh = vtk.vtkSTLReader()
    mesh.SetFileName(str(HERE.parent/'src/rosorin_description/meshes/base_link_mec.stl'))
    mesh.Update()
    hero = viewport(window,1030,124,1420,402,(0,0,.055),(.4,-.55,.35),.145,'#ffffff')
    if not args.maps:
        actor(hero, mesh, '#4a7793')
    # Cluster tiny features in the distant views only.
    small = vtk.vtkQuadricClustering()
    small.SetInputConnection(mesh.GetOutputPort())
    small.SetNumberOfDivisions(42,36,30)
    cars = [car(ren, small, color) for color in COLORS]
    shot = vtk.vtkWindowToImageFilter()
    shot.SetInput(window)
    shot.ReadFrontBufferOff()
    shot.ShouldRerenderOff()
    fonts = {(s,b):ImageFont.truetype(FONT+('Bold' if b else 'Regular')+'.ttc',s)
             for s,b in [(34,1),(23,1),(20,0),(18,0),(26,1),(17,0)]}
    def draw_frame(now):
        distances = []
        for (time,x,y,yaw),(body, halo, path) in zip(tracks,cars):
            xy = [np.interp(now,time,a) for a in [x,y]]
            heading = np.interp(now,time,yaw)
            angle = np.radians(heading)
            body.SetPosition(xy[0]-.00519*np.cos(angle),xy[1]-.00519*np.sin(angle),.023096)
            body.SetOrientation(0,0,heading)
            halo.SetPosition(*xy,.012)
            points = vtk.vtkPoints()
            for u,v in zip(x[time<now],y[time<now]):
                points.InsertNextPoint(u,v,.006)
            points.InsertNextPoint(*xy,.006)
            path.SetPoints(points)
            distances.append((np.hypot(np.diff(x),np.diff(y))[time[1:]<=now]).sum())
        window.Render()
        shot.Modified()
        shot.Update()
        im = Image.fromarray(vtk_to_numpy(shot.GetOutput().GetPointData().GetScalars()).reshape(H,W,3)[::-1])
        d = ImageDraw.Draw(im)
        def label(x,y,txt,size=20,bold=0,color=INK,anchor='lm'):
            d.text((x,y),txt,font=fonts[size,bold],fill=color,anchor=anchor)
        for j,((body,halo,_),color) in enumerate(zip(cars,COLORS)):
            ren.SetWorldPoint(*halo.GetPosition(),1.)
            ren.WorldToDisplay()
            px,py,_ = ren.GetDisplayPoint()
            px,py = round(px),round(H-py)
            dx = [-23,-23,23][j]
            dy = [-29,29,-29][j]
            if py+dy<118: dy=29
            if py+dy>814: dy=-29
            d.line((px+dx*.45,py+dy*.45,px+dx,py+dy),fill=color,width=2)
            cx,cy=px+dx,py+dy
            d.ellipse((cx-15,cy-15,cx+15,cy+15),fill=color,outline='white',width=2)
            label(cx,cy-1,str(j+1),20,0,'white','mm')
        label(34,47,'ROSOrin    /    三车协同探索',34,1)
        if timeout:
            label(995,51,f'诊断回放   ·   第 {halt_time:g} 秒时钟超时，保护停机',20,0,'#a63c10','rm')
        else:
            label(995,51,'Gazebo Classic   ·   仿真轨迹回放',20,0,SOFT,'rm')
        d.line((32,90,1406,90),fill='#c3d3db',width=2)
        label(1044,51,'仿真时间',20)
        label(1406,48,f'{now:05.1f} s',34,1,'#086967','rm')
        if args.maps:
            idx = int(np.searchsorted(times,now,side='right'))-1
            label(1036,124,'中央实收地图',23,1)
            label(1406,125,'ns-3 Wi-Fi',18,0,SOFT,'rm')
            if idx>=0:
                im.paste(tiles[idx],(1028,151))
                label(1042,474,'诊断覆盖率' if timeout else '有效覆盖率',20)
                value = f'{scores[idx]:.2%}' if np.isfinite(scores[idx]) else '待确认'
                label(1405,474,value,26,1,'#086967','rm')
        else:
            label(1225,437,'ROSOrin   ·   麦轮底盘',23,1,INK,'mm')
        label(1043,516,'累计行驶距离',23,1)
        for i,(distance,color) in enumerate(zip(distances,COLORS)):
            yy = 582 + i*74
            d.ellipse((1046,yy-10,1066,yy+10),fill=color)
            label(1085,yy,f'机器人  {i+1}',20)
            label(1400,yy,f'{distance:.2f} m',26,1,color,'rm')
        label(1043,796,'MS200 激光建图   ·   轮速与 IMU 融合',17,0,SOFT)
        label(1043,824,'墙体降低显示   ·   轨迹按记录插值',17,0,SOFT)
        label(34,870,f'{title}   /   {speed} 倍速回放',18,0,SOFT)
        d.line((325,871,1406,871),fill='#cad9e1',width=6)
        d.line((325,871,325+1081*(now-begin)/(end-begin),871),fill='#086967',width=6)
        return im

    if args.still is not None:
        draw_frame(args.still).save(args.output or HERE/f'{args.task}.png')
    else:
        output = args.output or HERE/f'{args.task}.mp4'
        fps = 15
        video = cv2.VideoWriter(str(output),cv2.VideoWriter_fourcc(*'avc1'),fps,(W,H))
        if not video.isOpened():
            raise RuntimeError(f'Cannot open {output}')
        try:
            for now in np.linspace(begin,end,int((end-begin)*fps/speed)+1):
                frame = cv2.cvtColor(np.array(draw_frame(now)),cv2.COLOR_RGB2BGR)
                video.write(frame)
            for _ in range(fps):
                video.write(frame)
        finally:
            video.release()
        print(output)


if __name__ == '__main__':
    main()
