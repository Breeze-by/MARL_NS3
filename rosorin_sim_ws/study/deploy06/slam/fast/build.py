"""Compile a separate Karto implementation; leave the snapshot libraries untouched."""
from pathlib import Path
import sys
import shutil
import subprocess

here=Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from host_paths import BASE as base
name='slam_toolbox'
src=here/'src'/name
build=here/'build'/name
if not build.exists():
    shutil.copytree(here.parent/'build'/name,build,symlinks=True)
shutil.copytree(here.parent/'src'/name,src,symlinks=True,dirs_exist_ok=True)
file=src/'lib/karto_sdk/src/Mapper.cpp'
code=file.read_text()

def replace(before,after):
    global code
    if code.count(before)!=1:
        raise ValueError(before)
    code=code.replace(before,after)

replace('#include <queue>', '''#include <queue>
#include <chrono>
#include <cstdlib>
#include <unordered_set>''')
replace('// enable this for verbose debug information', '''namespace {
using Clock=std::chrono::steady_clock;
const bool check_karto=std::getenv("ROSORIN_CHECK_KARTO")!=nullptr;
inline long us(Clock::time_point a,Clock::time_point b) {
  return std::chrono::duration_cast<std::chrono::microseconds>(b-a).count();
}
}
// enable this for verbose debug information''')
key='  kt_double squareY = math::Square(y);'
replace(key,key+'\n'+(here/'row.inc').read_text())
replace('      kt_double response = GetResponse(angleIndex, gridIndex);',
        '      kt_double response = dense ? row[x_pose*m_nAngles+angleIndex] : GetResponse(angleIndex, gridIndex);')
replace('  LocalizedRangeScanVector processed;', '  std::unordered_set<LocalizedRangeScan *> processed;')
replace('find(processed.begin(), processed.end(), pNearScan) != processed.end()', 'processed.count(pNearScan)')
code=code.replace('processed.push_back(', 'processed.insert(')
key='  kt_int32u nScans =\n    static_cast<kt_int32u>(m_pMapper->m_pMapperSensorManager->GetScans(rSensorName).size());'
replace(key,'''  const std::unordered_set<LocalizedRangeScan *> linked(nearLinkedScans.begin(),nearLinkedScans.end());
'''+key)
replace('''if (find(nearLinkedScans.begin(), nearLinkedScans.end(),
        pCandidateScan) != nearLinkedScans.end())''','''if (linked.count(pCandidateScan))''')
# Ceres computation/order and callback order are unchanged. Each snapshot gets
# a distinct corrected vertex; finish all work before clearing the solution.
first=code.index('    pSolver->Compute();',code.index('void MapperGraph::CorrectPoses()'))
last=code.index('    pSolver->Clear();',first)
code=code[:first]+'''    const auto start=Clock::now();
    pSolver->Compute();
    const auto solved=Clock::now();
    using Job=std::pair<LocalizedRangeScan *,Pose2>;
    std::vector<Job> jobs;
    std::unordered_set<LocalizedRangeScan *> touched;
    for (const auto & correction:pSolver->GetCorrections()) {
      auto scan=m_pMapper->m_pMapperSensorManager->GetScan(correction.first);
      if (scan) {
        if (!touched.insert(scan).second) {
          throw std::runtime_error("non-unique graph correction");
        }
        jobs.emplace_back(scan,correction.second);
      }
    }
    tbb::parallel_for_each(jobs,[](const Job & job){
      job.first->SetCorrectedPoseAndUpdate(job.second);
    });
    if (check_karto) {
      for (const auto & job:jobs) {
        const auto prior=job.first->GetPointReadings(false);
        job.first->SetCorrectedPoseAndUpdate(job.second);
        const auto & after=job.first->GetPointReadings(false);
        if (prior.size()!=after.size() ||
          !std::equal(prior.begin(),prior.end(),after.begin(),[](const auto & x,const auto & y) {
            auto same=[](double a,double b){return a==b || (std::isnan(a) && std::isnan(b));};
            return same(x.GetX(),y.GetX()) && same(x.GetY(),y.GetY());
          })) {
          throw std::runtime_error("06b: corrected point mismatch");
        }
      }
    }
    std::fprintf(stderr,"ROSOrinCorrections06b nodes=%zu solve_us=%ld update_us=%ld check=%d\\n",
      jobs.size(),us(start,solved),us(solved,Clock::now()),int(check_karto));
'''+code[last:]
point=code.index('kt_bool Mapper::Process(LocalizedRangeScan * pScan, Matrix3 * covariance)')
a=code.index('      m_pGraph->AddEdges(pScan, cov);',point)
b=code.index('    }\n\n    m_pMapperSensorManager->SetLastScan',a)
code=code[:a]+'''      const auto started=Clock::now();
      m_pGraph->AddEdges(pScan, cov);
      const auto linked=Clock::now();'''+code[a+len('      m_pGraph->AddEdges(pScan, cov);'):b]+'''      std::fprintf(stderr,"ROSOrinKarto06b node=%d links_us=%ld loop_us=%ld check=%d\\n",
        int(pScan->GetUniqueId()),us(started,linked),us(linked,Clock::now()),int(check_karto));
'''+code[b:]
file.write_text(code)
root='/project/workspace'
cmd=['/usr/bin/bwrap','--unshare-user','--uid','0','--gid','0','--die-with-parent',
     '--ro-bind',base/'isolation/rootfs','/','--tmpfs','/tmp','--dev','/dev','--ro-bind','/proc','/proc',
     '--ro-bind',base,'/project','--ro-bind',src,f'{root}/src/{name}',
     '--bind',build,f'{root}/build/{name}','--chdir',f'{root}/build/{name}',
     '/usr/bin/env','-i','PATH=/usr/bin:/bin','HOME=/tmp','LANG=C.UTF-8']
subprocess.run(cmd+['make','-B','-j1','kartoSlamToolbox/fast'],check=True)
install=here/'install'
install.mkdir(exist_ok=True)
shutil.copyfile(build/'lib/karto_sdk/libkartoSlamToolbox.so',install/'libkartoSlamToolbox.so')
