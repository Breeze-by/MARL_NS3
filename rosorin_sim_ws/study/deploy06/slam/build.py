"""Reproduce the 05 ROS SLAM build plus a private map producer. No shared writes."""
from pathlib import Path
import sys
import shutil
import subprocess

here=Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from host_paths import BASE as base, REPO as repo
name='slam_toolbox'
src=here/'src'/name
build=here/'build'/name
install=here/'install'
if not build.exists():
    shutil.copytree(base/'workspace/build'/name,build,symlinks=True)
# Reapply only the SLAM portion of the original 05 patch on clean inputs.
shutil.copytree(repo/'workspace/src'/name,src,symlinks=True,dirs_exist_ok=True)
patch=(repo/'tools/tb_t98/motion.patch').read_text()
subprocess.run(['patch','--batch','-p1','--fuzz=0'],input=patch[patch.index('--- a/slam_toolbox/'):],
               text=True,check=True,cwd=src.parent)
shutil.copyfile(here/'snapshot.hpp',src/'src/snapshot.hpp')
header=src/'include/slam_toolbox/slam_toolbox_common.hpp'
text=header.read_text()
text=text.replace('boost::mutex map_to_odom_mutex_','boost::mutex map_builder_mutex_;\n  long scan_wait_us_=0, scan_work_us_=0;\n  boost::mutex map_to_odom_mutex_')
header.write_text(text)
common=src/'src/slam_toolbox_common.cpp'
text=common.read_text().replace('#include <chrono>','#include <chrono>\n#include "snapshot.hpp"')
first=text.index('  boost::mutex::scoped_lock lock(smapper_mutex_);',text.index('bool SlamToolbox::updateMap()'))
end=text.index('\n}',first)
text=text[:first]+(here/'update.inc').read_text().rstrip()+text[end:]
first=text.index('  boost::mutex::scoped_lock lock(smapper_mutex_);',text.index('// Add the localized range scan'))
end=text.index('  bool processed',first)
text=text[:first]+'''  const auto requested = projection::Clock::now();
  boost::mutex::scoped_lock lock(smapper_mutex_);
  const auto entered = projection::Clock::now();
  scan_wait_us_ = std::max(scan_wait_us_, projection::microseconds(requested, entered));
'''+text[end:]
at=text.index('  return range_scan;', first)
text=text[:at]+'''  scan_work_us_ = std::max(scan_work_us_,
    projection::microseconds(entered, projection::Clock::now()));
'''+text[at:]
common.write_text(text)
root='/project/workspace'
cmd=['/usr/bin/bwrap','--unshare-user','--uid','0','--gid','0','--die-with-parent',
     '--ro-bind',base/'isolation/rootfs','/','--tmpfs','/tmp','--dev','/dev','--ro-bind','/proc','/proc',
     '--ro-bind',base,'/project','--ro-bind',src,f'{root}/src/{name}',
     '--bind',build,f'{root}/build/{name}','--chdir',f'{root}/build/{name}',
     '/usr/bin/env','-i','PATH=/usr/bin:/bin','HOME=/tmp','LANG=C.UTF-8']
# Rebuild all three ABI-sharing objects and dependencies, in the private tree.
subprocess.run(cmd+['make','-B','-j3','toolbox_common/fast','multirobot_slam_toolbox/fast',
                    'multirobot_slam_toolbox_node/fast'],check=True)
install.mkdir(exist_ok=True)
for file in ('libtoolbox_common.so','libmultirobot_slam_toolbox.so','multirobot_slam_toolbox_node'):
    shutil.copyfile(build/file,install/file)
    (install/file).chmod(0o755)
