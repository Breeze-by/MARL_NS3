"""Build the lab-only WMM outage worker against the pinned 13 ns-3.40 DSOs."""
from pathlib import Path
import subprocess
import shutil
import sys

here=Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from host_paths import REPO as project
ns=project.parent/'ns3-lto-portable-followup02/build'
source=project/'local-runs/rosodrop02/wifi-link.cc'
compact='--compact' in sys.argv
buffered='--buffered' in sys.argv
dest=here/('radio-buffered' if buffered else 'radio-compact' if compact else 'radio')
dest.mkdir(exist_ok=True)
if not (dest/'lib').exists():
    shutil.copytree(source.parent/'native/lib',dest/'lib')
code=source.read_text()
# Explicit native settings: the original burst mode is fixed at 800 ms for tb2.
for old,new in [('void pathLoss(double db) {','bool allLinks=false; int64_t outageEnd=26300000000LL;\nvoid pathLoss(double db) {'),
        ('mode!="burst" || i==2','mode!="burst" || allLinks || i==2'),
        ('OFFSET+26300000000LL','OFFSET+outageEnd'),
        ('if(setting=="burst") return;', '''if(setting=="brief" || setting=="blackout" || setting=="isolate"){
        mode="burst"; allLinks=setting=="blackout";
        if(setting=="brief") outageEnd=25620000000LL;
        return;
    }
    if(setting=="burst") return;''')]:
    if code.count(old)!=1:
        raise ValueError(old)
    code=code.replace(old,new)
if compact:
    # No per-packet formatting or debug pcaps in this arm. The MAC counters,
    # actual bursts, TCP frame ledger, physics and ns-3 model stay untouched.
    code=code.replace('return now()>=TRACE_FIRST && now()<traceLast;', 'return false;')
if buffered:
    # Buffer textual evidence on this process, keeping the native event stream,
    # reference radio settings, PCAPs and /clock unchanged. Write timing on close.
    code='#include <chrono>\n#include <ctime>\n'+code
    code=code.replace('void serve() {', """void serve() {
    static char tickBuf[12<<20], ledgerBuf[2<<20], traceBuf[12<<20];
    ticks.rdbuf()->pubsetbuf(tickBuf,sizeof tickBuf);
    ledger.rdbuf()->pubsetbuf(ledgerBuf,sizeof ledgerBuf);
    trace.rdbuf()->pubsetbuf(traceBuf,sizeof traceBuf);
    auto wall=[](){return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();};
    auto cpu=[](){timespec ts{}; clock_gettime(CLOCK_THREAD_CPUTIME_ID,&ts);
        return ts.tv_sec*1000000000LL+ts.tv_nsec;};
    std::vector<std::array<int64_t,4>> steps;
    steps.reserve(24000);""")
    code=code.replace('input(prefix,12);\n        uint64_t raw=',"""input(prefix,12);
        auto wallStart=wall(); auto cpuStart=cpu();
        uint64_t raw=""")
    code=code.replace('        replies.clear();',"""        steps.push_back({target, wallStart, wall()-wallStart, cpu()-cpuStart});
        replies.clear();""")
    code=code.replace('    ending=true;',"""    std::ofstream times(path+"/work.csv");
    times<<"target_ns,host_start_ns,host_elapsed_ns,cpu_ns"<<std::endl;
    for(const auto &r:steps) times<<r[0]<<','<<r[1]<<','<<r[2]<<','<<r[3]<<'\\n';
    times.close();
    ending=true;""")
cc=dest/'worker.cc'
cc.write_text(code)
subprocess.run(['g++','-std=c++17','-O2','-DNDEBUG','-Wall','-Wextra','-isystem',
                str(ns/'include'),str(cc),'-Wl,--no-as-needed','-Wl,-rpath,$ORIGIN/lib',
                *map(str,sorted((dest/'lib').glob('libns3.40-*.so'))),'-Wl,--as-needed',
                '-lz','-pthread','-o',str(dest/'worker')],check=True)
