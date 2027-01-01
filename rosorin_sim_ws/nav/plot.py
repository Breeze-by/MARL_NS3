"""Plot observed Nav2 feedback on the saved SLAM raster, outside ROS."""
from pathlib import Path
import re
import sys
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.font_manager import FontProperties
from PIL import Image
import numpy as np
import yaml

run = Path(sys.argv[1])
meta = yaml.safe_load((run / 'slam.yaml').read_text())
raster = np.asarray(Image.open(run / meta['image']))
x, y, _ = meta['origin']
h, w = np.array(raster.shape) * meta['resolution']
log = (run / 'result.log').read_text()
goal, *samples = re.findall(r'position:\s+x: (\S+)\s+y: (\S+)', log)
gx, gy = map(float, goal)
px, py = np.asarray(samples, dtype=float).T
font = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
fig, ax = plt.subplots(figsize=(8.4, 7), layout='constrained')
ax.imshow(np.digitize(raster, [100, 230]), extent=(x, x+w, y, y+h),
          cmap=ListedColormap(['#172d42','#c0ced5','#f6fafc']), vmin=0, vmax=2,
          interpolation='nearest')
ax.plot(px, py, lw=3, color='#007b8b', label='Nav2 反馈轨迹')
ax.scatter(px[0], py[0], color='#007b8b', marker='s', s=65, label='起点', zorder=3)
ax.scatter(px[-1], py[-1], facecolor='white', edgecolor='#007b8b', lw=2, s=60,
           label='末次反馈', zorder=3)
ax.scatter(gx, gy, color='#d44921', s=135, marker='*', label='目标', zorder=3)
ax.legend(prop=font, loc='lower center', bbox_to_anchor=(0.5, 0.06), ncol=4, frameon=False)
ax.set_xlabel('x (m)')
ax.set_ylabel('y (m)')
ax.set_title('ROSOrin 单车仿真 · 激光建图与自主导航', fontproperties=font, fontsize=17, pad=14)
fig.savefig(run / 'navigation.png', dpi=150)
