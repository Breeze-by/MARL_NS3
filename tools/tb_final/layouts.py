"""Offline geometry diagram from the sealed scenarios. Never imported by the HQ."""
import argparse
import json
from pathlib import Path
import runpy

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle
import numpy as np

from tools.exp02.scenarios import LASER_X
from tools.tb_final.maps import NEW, ROOT, fixtures


LABELS = {
    'z': ('折线挡墙', '绕过交替开口'),
    'w': ('宽门房间', '九区多门与分散起步'),
    'p': ('侧龛柱廊', '柱后阴影与侧龛'),
    'r': ('环廊房间', '集中起步与内外环分工'),
    'd': ('双环办公室', '南廊起步与四处错位门'),
    'o': ('错位房间', '相邻房间门洞错开'),
    'x': ('交叉走廊', '交叉口和分支尽头'),
    'h': ('开放厅', '柱后遮挡与远端角落'),
    'b': ('单车瓶颈', '两侧起步可看见通道'),
    's': ('交错货架', '货架间横向通道错开'),
}


def draw(task, output):
    # Reuse the original stage-v2 ray/box test and visual/collision verification.
    geom = runpy.run_path(str(ROOT/'local-runs/base26/fixtures/generate.py'))
    ink, muted, accent = '#162F44', '#415D71', '#086653'
    fill = ['#EDF2F6', '#FDE6A9', '#FFFDFC']
    robots = dict(tb1='#0E67A0', tb2='#00816C', tb3='#C34520')
    plt.rcParams.update({'font.family':'Noto Sans CJK JP', 'text.color':ink, 'font.size':11})
    fig, axes = plt.subplots(2, 5, figsize=(17.8, 8.9))
    fig.subplots_adjust(left=.023, right=.977, top=.795, bottom=.132, wspace=.082, hspace=.42)
    fig.text(.025, .937, '十张地图的三车起点与静止视野', size=20, weight='bold')
    fig.text(.025, .887, '上排前四图沿用上一批布局，下排前四图来自 EXP-06。右侧两张新图分别考察集中和分散起步。', color=muted, size=12)
    legend = [Line2D([], [], marker='o', markersize=8, color=c, ls='none', label=n)
              for n,c in robots.items()]
    legend.extend(Patch(facecolor=c, edgecolor='#ABBEC9', lw=.5, label=label)
                  for c,label in zip([fill[2], fill[1], fill[0]], ['初始可直视', '初始不可直视', '参考区以外']))
    fig.legend(handles=legend, loc='upper right', bbox_to_anchor=(.98, .981), ncol=6,
               frameon=False, columnspacing=1.1, handlelength=1.3, handletextpad=.4)
    for ax, (key, (name, note)) in zip(axes.flat, LABELS.items(), strict=True):
        source = task/'fixtures'/key
        scene = json.loads((source/'scene.json').read_text())
        q = json.loads((source/'qualification.json').read_text())
        world = ROOT/scene['world_relative_phase']
        boxes = geom['verified_boxes'](world)
        if key in NEW and not np.allclose(boxes, fixtures.OUTER + NEW[key][2], rtol=0., atol=1e-10):
            raise ValueError(f'{key}: published geometry differs from the declared layout')
        spawns = {r['name']:(r['x'], r['y']) for r in scene['robots']}
        ref,_ = fixtures.load_reference(world, ROOT/'assets/gazebo_models', list(spawns.values()))
        if not q['qualified'] or ref.reference_free.sum() != q['reference_cells'] or any(
                r['yaw'] != 0 for r in scene['robots']):
            raise ValueError(f'{key}: inconsistent scenario or nonzero start yaw')
        lasers = [(x+LASER_X,y) for x,y in spawns.values()]
        _, visible = geom['visibility'](boxes, ref, lasers)
        ratio = visible.sum()/q['reference_cells']
        print(key, q['reference_cells'], int(visible.sum()), f'{ratio:.2%}')
        low, bottom, high, top = ref.bounds
        ax.imshow(ref.reference_free.astype(int)+visible, origin='lower', cmap=ListedColormap(fill),
                  vmin=0, vmax=2, extent=(low,high,bottom,top), interpolation='nearest')
        for x0,y0,x1,y1 in boxes:
            ax.add_patch(Rectangle((x0,y0), x1-x0, y1-y0, fc='#42576A', ec='none'))
        for n,(x,y) in spawns.items():
            ax.scatter(x,y,s=50,color=robots[n],edgecolors='white',lw=1.05,zorder=4)
        ax.set_axis_off()
        ax.text(0,1.052,f'{key}   {name}',transform=ax.transAxes,size=13,weight='bold')
        ax.text(1,1.052, f'{ratio:.2%}',transform=ax.transAxes,ha='right',size=12,
                color='#AC3B17' if ratio >= .95 else accent, weight='bold')
        ax.text(.5,-.101,note,transform=ax.transAxes,ha='center',size=11,color=muted)
    fig.text(.025,.032,'百分比为三个雷达起点在 10 m 内能直接看到的可达自由格中心占比。按连续角度计算，忽略同伴遮挡、采样与噪声。实际覆盖由 SLAM 有效样本判定。',color=muted,size=11.5)
    with output.open('xb') as stream:
        fig.savefig(stream,format='png',dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',default='tbfinal16')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    draw(ROOT/'local-runs'/args.task,args.output)
