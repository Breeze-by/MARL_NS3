"""Derive a fixed, unequal WMM comparison from the AP-to-tb2 outage worker."""
from pathlib import Path
import shutil
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO
RUNS = REPO / 'local-runs'
sys.path.insert(0,str(RUNS.parent))
from tools.tb_comm.limits import replace_once


def derive(text):
    # User priorities are mapped to EDCA by ns-3 SelectQueueByDSField. Set
    # both ends at connection creation; no change to priority during a loss.
    text = replace_once(text, 'void setup() {', '''InetSocketAddress tagged(Ipv4Address address, uint16_t port, int i) {
    constexpr uint8_t tid[] = {0,1,0,4}; // loopback, tb1 BK, tb2 BE, tb3 VI
    InetSocketAddress endpoint(address,port);
    endpoint.SetTos(tid[i] << 5);
    return endpoint;
}

void setup() {''')
    text=text.replace('InetSocketAddress(ip,SERVER+i)','tagged(ip,SERVER+i,i)')
    text=replace_once(text,'InetSocketAddress(i?addresses.GetAddress(0):ip,CLIENT+i)',
                      'tagged(i?addresses.GetAddress(0):ip,CLIENT+i,i)')
    text=replace_once(text,'std::array<Ptr<WifiMacQueue>,N> queues;', '''std::array<std::array<Ptr<WifiMacQueue>,4>,N> queues;''')
    for key,typ in [('backoffs','uint64_t'),('lastBackoff','int64_t'),('lastCw','uint32_t')]:
        text=replace_once(text,f'std::array<{typ},N> {key}',f'std::array<std::array<{typ},4>,N> {key}')
        text=text.replace(key+'[i]',key+'[i][ac]')
    text=replace_once(text,'            s.max_queue=std::max<uint64_t>(s.max_queue,queues[i]->GetNPackets());',
                      '''            uint64_t depth=0;
            for (auto& queue:queues[i]) depth+=queue->GetNPackets();
            s.max_queue=std::max(s.max_queue,depth);''')
    text=replace_once(text,'void draw(int i,bool backoff,','void draw(int i,AcIndex ac,bool backoff,')
    text=replace_once(text,'i).emit(std::to_string(slots));',
                      'i).emit("ac="+std::to_string(ac)+";slots="+std::to_string(slots));')
    text=replace_once(text,'            detail+=";be_cw="','''            const auto ac=h.IsQosData()?QosUtilsMapTidToAc(h.GetQosTid()):AC_BE;
            detail+=";ac="+std::to_string(ac)+";cw="''')
    text=text.replace(';be_last_draw=', ';last_draw=').replace(';be_draw_g_ns=', ';draw_g_ns=')
    text=replace_once(text,'        auto be=m->GetQosTxop(AC_BE); queues[i]=be->GetWifiMacQueue();','')
    return replace_once(text,'''        connect(queues[i],"Enqueue",MakeBoundCallback(&mpduEvent,i,false));
        connect(be,"BackoffTrace",MakeBoundCallback(&draw,i,true));
        connect(be,"CwTrace",MakeBoundCallback(&draw,i,false));''',
    '''        for (auto ac:{AC_BK,AC_BE,AC_VI,AC_VO}) {
            auto txop=m->GetQosTxop(ac);
            queues[i][ac]=txop->GetWifiMacQueue();
            connect(queues[i][ac],"Enqueue",MakeBoundCallback(&mpduEvent,i,false));
            connect(txop,"BackoffTrace",MakeBoundCallback(&draw,i,ac,true));
            connect(txop,"CwTrace",MakeBoundCallback(&draw,i,ac,false));
        }''')


if __name__=='__main__':
    template = RUNS/'rosodrop01'
    dest = RUNS/'rosodrop02'
    text = derive((template/'wifi-link.cc').read_text())
    dest.mkdir()
    (dest/'wifi-link.cc').write_text(text)
    shutil.copy2(template/'build.sh',dest/'build.sh')
    subprocess.run(['bash','build.sh',str(dest/'native')],cwd=dest,check=True)
