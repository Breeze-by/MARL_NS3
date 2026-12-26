"""Join native station association events, RF evidence and MR3 TCP reads."""
import csv
from collections import defaultdict
import json
import math
from pathlib import Path


OPEN = 27_000_000_000
SWITCH = (OPEN,32_000_000_000,37_000_000_000)
PROFILES = {mode:dict(ap_nodes=[0,4],ap_xyz=[[0,0,1.5],[3,0,1.5]],ssid='MR3-Waffle',
                      csma_bps=10**9,csma_delay_ns=2000,shadow_db=160,ap4_open_ns=OPEN,
                      ap0_block_ns=list(SWITCH) if mode=='roam' else [])
            for mode in ('dual','roam')}


def trace(directory,mode,macs):
    events = defaultdict(list)
    transitions = defaultdict(list)
    channel = defaultdict(list)
    air = defaultdict(list)
    ap0,ap4 = macs
    with (directory/'roam.csv').open() as stream:
        for r in csv.DictReader(stream):
            t,i,bssid,event = int(r['g_ns']),int(r['node']),r['bssid'],r['event']
            if i not in (1,2,3) or bssid not in macs:
                raise ValueError(f'Unexpected radio {r}')
            if event in ('Open','Block'):
                events[i].append((t,event,bssid))
            elif event in ('Assoc','DeAssoc'):
                transitions[i].append((t,event,bssid))
            elif event in ('ChannelUp','ChannelDown'):
                blocked = t<OPEN if bssid==ap4 else mode=='roam' and t>=SWITCH[i-1]
                expected = 16-46.78453768787386-20*math.log10(float(r['distance_m']))-160*blocked
                if not math.isclose(float(r['rx_dbm']),expected,abs_tol=.01):
                    raise ValueError(f'Incorrect bidirectional attenuation {r}')
                channel[i,bssid,event].append(t)
            elif event in ('AirUp','AirDown'):
                air[i,event[3:].lower()].append(dict(g_ns=t,bssid=bssid,rx_begin_ns=int(r['rx_begin_ns']),
                                                     tcp_seq=int(r['tcp_seq']),
                                                     tcp_bytes=int(r['tcp_bytes']),rx_dbm=float(r['rx_dbm'])))
            else:
                raise ValueError(f'Unexpected roaming evidence {r}')
    for i,t in enumerate(SWITCH,1):
        expected = [(-3_000_000_000,'Block',ap4),(OPEN,'Open',ap4)]
        if mode=='roam':
            expected.append((t,'Block',ap0))
        if events[i]!=expected:
            raise ValueError(f'Unexpected exposure times for tb{i}: {events[i]}')
        for direction in ('ChannelUp','ChannelDown'):
            for bssid,change in ((ap4,OPEN),(ap0,t if mode=='roam' else None)):
                times = channel[i,bssid,direction]
                if (len(times)!=1+int(change is not None) or times[0]>=0
                        or change is not None and times[1]<change):
                    raise ValueError(f'Missing RF witness for tb{i} on {bssid}: {times}')
    return transitions,air


def segment(packets,frame,bssid):
    """The air segment covering the last byte of this exact MR3 message."""
    last = frame['tcp_seq']+frame['bytes']-1
    for p in packets:
        # Within an A-MPDU a constituent can reach TCP before the PHY
        # reports all successful constituents at the end of the PPDU.
        if ((bssid is None or p['bssid']==bssid)
                and frame['capture_ns']<=frame['write_ns']<=p['rx_begin_ns']<=frame['rx_ns']
                and p['rx_begin_ns']<=p['g_ns']
                and p['tcp_seq']<=last<p['tcp_seq']+p['tcp_bytes']):
            return p
    raise ValueError(f"No corresponding over-air TCP byte on {bssid} for MR3 frame {frame['id']}")


def history(seq,mode,ap0,ap4,switch,end_ns):
    """Follow every STA association. A transient AP4 join need not carry any TCP data."""
    current = None
    previous = None
    for t,event,bssid in seq:
        if (previous is not None and t<previous or bssid==ap4 and (t<OPEN or mode=='dual')
                or event=='Assoc' and current is not None
                or event=='DeAssoc' and current!=bssid):
            raise ValueError(f'Inconsistent native association history: {seq}')
        current = bssid if event=='Assoc' else None
        previous = t
    if not seq or seq[0][0]>=0 or seq[0][2]!=ap0 or current!=(ap4 if mode=='roam' else ap0):
        raise ValueError(f'Unexpected initial or final AP: {seq}')
    robot = dict(switch_ns=switch,initial_ns=seq[0][0],deassoc_ns=None,reassoc_ns=None,
                 stable_reassoc_ns=None,events=[dict(g_ns=t,event=e,bssid=b) for t,e,b in seq])
    if mode=='roam':
        losses = [t for t,e,b in seq if t>=switch and e=='DeAssoc' and b==ap0]
        joins = [t for t,e,b in seq if t>=switch and e=='Assoc' and b==ap4]
        if not losses or not joins or not switch<=losses[0]<joins[0]<=joins[-1]<end_ns:
            raise ValueError(f'Missing AP0 to AP4 transition after exposure: {seq}')
        robot.update(deassoc_ns=losses[0],reassoc_ns=joins[0],stable_reassoc_ns=joins[-1])
    return robot


def verify(directory,mode,end_ns):
    summary = json.loads((directory/'summary.json').read_bytes())
    ap0,ap4 = (summary['stats'][i]['mac'] for i in (0,4))
    if (ap0==ap4 or summary['mode'] not in (mode,'replay:'+mode) or not summary['clean']
            or summary['udp_sent'] or summary['load_mbps'] or summary['loss_db']):
        raise ValueError('Invalid native dual AP configuration or incomplete delivery')
    transitions,air = trace(directory,mode,(ap0,ap4))
    flows = defaultdict(list)
    with (directory/'txrx.csv').open() as stream:
        for item in csv.DictReader(stream):
            t = int(item['rx_ns'])
            if 26_000_000_000<=t<min(45_000_000_000,end_ns) and item['channel']!='0':
                flows[int(item['channel']),'up' if item['src']!='0' else 'down'].append(
                    {k:int(v) for k,v in item.items()})
    robots = {}
    for i,switch in enumerate(SWITCH,1):
        robot = history(transitions[i],mode,ap0,ap4,switch,end_ns)
        first = robot['reassoc_ns'] or switch
        start = robot['stable_reassoc_ns'] or switch
        for direction in ('up','down'):
            frames = flows[i,direction]
            before = next((r for r in reversed(frames) if r['rx_ns']<switch),None)
            after = next((r for r in frames if r['rx_ns']>=start),None)
            fresh = next((r for r in frames if r['capture_ns']>=start),None)
            if not before or not after or not fresh or before['seq']>=after['seq']:
                raise ValueError(f'Missing TCP recovery for tb{i} {direction}')
            first_after = next(r for r in frames if r['rx_ns']>=first)
            packets = air[i,direction]
            ap = ap4 if mode=='roam' else ap0
            # A TCP read can straddle a reference instant. Earlier bytes may
            # even arrive out of order on the old AP and wait in reassembly.
            # Only a newly admitted message proves fresh delivery on the new AP.
            in_flight = after['capture_ns']<start
            received = segment(packets,after,None if mode=='roam' and in_flight else ap)
            robot[direction] = dict(before=before,first_after=first_after,after=after,fresh=fresh,
                gap_ns=after['rx_ns']-before['rx_ns'],
                after_in_flight=in_flight,after_segment_started_before_reference=received['rx_begin_ns']<start,
                before_segment=segment(packets,before,ap0),after_segment=received,
                fresh_segment=segment(packets,fresh,ap))
        robots[f'tb{i}'] = robot
    return dict(ap0=ap0,ap4=ap4,robots=robots)


if __name__=='__main__':
    import sys
    for folder in sys.argv[1:]:
        path = Path(folder)
        result = verify(path,path.name,45_000_000_000)
        with (path/'roam-audit.json').open('x') as stream:
            json.dump(result,stream,indent=2)
        print(folder,*(f"{r['gap_ns']/1e9:.4f}" for robot in result['robots'].values()
                       for r in (robot['up'],robot['down'])))
