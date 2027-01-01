"""Optional 06c Karto extension. Keep the 06a and 06b trees read-only."""
import shlex
import shutil
import subprocess
from pathlib import Path
import sys

here=Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from host_paths import BASE as base
prior=here.parent/'fast'
src=here/'src'
build=here/'build'
install=here/'install'
shutil.copytree(prior/'src/slam_toolbox/lib/karto_sdk',src,dirs_exist_ok=True)
build.mkdir(exist_ok=True)
file=src/'include/karto_sdk/Mapper.h'
code=file.read_text()
begin=code.index('  inline void SmearPoint(')
end=code.index('\nprotected:',begin)
native=code[begin:end]
cut=native.index('    // apply kernel')
optimized=native[:cut]+'''    // GridIndex includes the ROI translation. The same padded grid and
    // kernel as the original loop are used, including at all four edges.
    const auto stride = GetWidthStep();
    const auto size = m_KernelSize;
    for (kt_int32s j = -halfKernel; j <= halfKernel; ++j) {
      // m_pKernel and the grid are distinct allocations.
      kt_int8u * __restrict__ line = GetDataPointer() + gridIndex + j*stride - halfKernel;
      const auto kernel = m_pKernel + size * (j + halfKernel);
      for (kt_int32s i = 0; i < size; ++i) {
        line[i] = std::max(line[i], kernel[i]);
      }
    }
  }
'''
file.write_text(code[:begin]+native.replace('SmearPoint(', 'SmearPointReference(')+optimized+code[end:])
source=src/'src/Mapper.cpp'
source.write_text(source.read_text().replace('ROSOrinKarto06b node=', 'ROSOrinKarto06b smear=1 node='))
shutil.copyfile(here/'compare.cpp',src/'compare.cpp')
old=prior/'build/slam_toolbox/lib/karto_sdk'
settings=(old/'CMakeFiles/kartoSlamToolbox.dir/flags.make').read_text()
flags=[v for line in settings.splitlines() if line.startswith('CXX_')
       for v in shlex.split(line.split(' = ',1)[1])]
link=shlex.split((old/'CMakeFiles/kartoSlamToolbox.dir/link.txt').read_text())
libraries=link[link.index('-Wl,-rpath,/opt/ros/humble/lib'):]
source_dir='/project/workspace/src/slam_toolbox/lib/karto_sdk'
work_dir='/project/workspace/build/slam_toolbox/lib/karto_sdk'
cmd=['/usr/bin/bwrap','--unshare-user','--uid','0','--gid','0','--die-with-parent',
     '--ro-bind',base/'isolation/rootfs','/','--tmpfs','/tmp','--dev','/dev','--ro-bind','/proc','/proc',
     '--ro-bind',base,'/project','--ro-bind',src,source_dir,
     '--bind',build,work_dir,'--chdir',work_dir,'/usr/bin/env','-i','PATH=/usr/bin:/bin',
     'HOME=/tmp','LANG=C.UTF-8','LD_LIBRARY_PATH=/opt/ros/humble/lib:.']
lib='libkartoSlamToolbox.so'
subprocess.run(cmd+['c++',*flags,'-shared','-Wl,-soname,'+lib,'-o',lib,
                   source_dir+'/src/Karto.cpp',source_dir+'/src/Mapper.cpp',*libraries],check=True)
subprocess.run(cmd+['c++',*flags,source_dir+'/compare.cpp','-o','compare','./'+lib,*libraries],check=True)
subprocess.run(cmd+['./compare'],check=True)
install.mkdir(exist_ok=True)
shutil.copyfile(build/lib,install/lib)
