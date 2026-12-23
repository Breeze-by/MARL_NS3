"""Extract the frozen bench measurements and the independent radio outage check.

No worker is started here. Each directory contains a completed invocation of
tools.tb_wifi.calibrate, or a partial native summary from a failed run.
"""
from collections import Counter
import csv
import json
from pathlib import Path

from . import evidence, pcap
from .calibrate import DEV, HEADER, NS


BASE = DEV/'validation'


def read(path):
    return json.loads(path.read_bytes())


def outage(directory):
    """Separate attempted MPDUs and MAC retries from TCP recovery."""
    cutoff = 28*NS
    info = read(directory/'summary.json')
    tally = Counter()
    example = None
    for path in sorted(directory.glob('node*.pcap')):
        for r in pcap.packets(path):
            if r['kind']!='tcp' or not r['payload']:
                continue
            if r['ns']-info['offset_ns']>=cutoff:
                tally['restored_rx' if r['rx'] else 'restored_tx']+=1
                continue
            if example is None and not r['rx']:
                example = dict(node=path.stem,record=r['record'],sport=r['sport'],dport=r['dport'],
                               tcp_seq=r['tcp_seq'],bytes=len(r['payload']))
            tally['muted_rx' if r['rx'] else 'muted_tx']+=1
            if not r['rx']:
                tally['muted_mac_retry']+=r['retry']

    attempts = []
    with (directory/'trace.csv').open() as trace:
        for n,r in enumerate(csv.DictReader(trace),2):
            if (r['event']=='TcpTx' and int(r['tcp_bytes'])>0
                    and all(int(r[key])==example[key] for key in ('sport','dport','tcp_seq'))):
                attempts.append(dict(trace_line=n,g_ns=int(r['g_ns']),bytes=int(r['tcp_bytes'])))
    with (directory/'txrx.csv').open() as records:
        rows = list(csv.DictReader(records))
    business = [int(r['rx_ns']) for r in rows if int(r['channel'])]
    control = [int(r['rx_ns']) for r in rows if not int(r['channel'])]
    if (not tally['muted_tx'] or tally['muted_rx'] or not tally['restored_rx']
            or not control or max(control)>=cutoff or min(business)<cutoff
            or not attempts or not attempts[0]['g_ns']<cutoff<=attempts[-1]['g_ns']):
        raise ValueError('Failed independent outage or continued supervision check')
    return dict(muted_tx=tally['muted_tx'],muted_rx=tally['muted_rx'],
                muted_mac_retry=tally['muted_mac_retry'],restored_rx=tally['restored_rx'],
                restored_tx=tally['restored_tx'],first_segment=example,
                tcp_transmissions_same_start_seq=attempts,wireless_mr3_received=len(business),
                first_rx_ns=min(business),last_rx_ns=max(business),supervisor_mr3_received=len(control),
                scope='All captured TCP data MPDUs across radios, G24.95 to min(G35, end). '
                      'Application receipts use txrx.csv including recovery after G35.')


def probes(directory):
    with (directory/'txrx.csv').open() as stream:
        ledger = {int(r['id']):{k:int(v) for k,v in r.items()} for r in csv.DictReader(stream)}
    summary = read(directory/'summary.json')
    for _,_,batch in pcap.replay(directory/'replay.bin'):
        for _,packet in batch:
            ident = HEADER.unpack_from(packet)[7]
            row = ledger[ident]
            if not row['channel']:
                continue
            m = evidence.verify_packet(directory,packet,row,summary)
            if not (m['mac_reply'] and m['tcp_ack']):
                raise ValueError('Missing separate MAC and TCP acknowledgments')
            yield dict(mcs=summary['mcs'],application_bytes=len(packet),node=m['rx_node'],
                       **{k:m[k] for k in ('psdu_bytes','model_duration_ns','phy_duration_ns',
                          'with_sig_b_ns','distance_m','propagation_ns','predicted_dbm','rx_dbm',
                          'noise_dbm','tx_records','rx_records')},
                       mac_ack=m['mac_reply']['kind'],tcp_ack=m['tcp_ack']['tcp_ack'])


def measured(directory):
    info = read(directory/'summary.json')
    record = directory/'bench.json'
    row = read(record) if record.is_file() else {}
    s = info['stats']
    return dict(source=directory.relative_to(BASE).as_posix(),mode=info['mode'],clean=info['clean'],
                error='' if record.is_file() else (directory/'worker.log').read_text().strip(),
                load_mbps=info['load_mbps'],loss_db=info['loss_db'],seed=info['seed'],
                native_end_g=info['final_ns']/NS,
                **{k:row.get(k) for k in ('offered','offered_bytes','received_by_cutoff','received',
                    'within_100ms','p50_ms','p95_ms','max_ms','wall_s','worker_cpu_s')},
                udp_received_bytes=info['udp_bytes'],
                **{f"sta{r['node']}_dbm":round(r['rx_signal_sum_dbm']/r['rx_signal_n'],4)
                   if r['rx_signal_n'] else None for r in s[1:4]},
                **{k:sum(r[k] for r in s[:4]) for k in ('data_mpdu','retries','mac_drop','tcp_retx')},
                background_air_s=s[4]['tx_air_ns']/NS)


def write(path,rows):
    with path.open('x',newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def replay_report(case,directory):
    """Compare the same binary excerpt in independent wireless conditions."""
    original = case/'wifi/replay.bin'
    source = original.read_bytes()
    samples = [b for _,_,frames in pcap.replay(original) for _,b in frames]
    goal = next(b for b in samples if HEADER.unpack_from(b)[6] in evidence.GOALS)
    ident = HEADER.unpack_from(goal)[7]
    uuid = goal[HEADER.size+4:HEADER.size+20].hex()
    recorded = read(case.parent/'comm-audit'/f'{case.name}.json')
    if recorded['state']!='VERIFIED' or recorded['evidence']['air']['e2e']['uuid']!=uuid:
        raise ValueError('Unexpected application sample')
    rows = []
    for mode in ('good','poor','weak','off'):
        d = directory/mode
        info,bench = read(d/'summary.json'),read(d/'bench.json')
        if ((d/'replay.bin').read_bytes()!=source or not info['clean']
                or info['frames_out']!=len(samples) or info['bytes_out']!=sum(map(len,samples))
                or bench['verified_bytes']!=info['bytes_out']):
            raise ValueError(f'{mode}: incomplete recovery or changed source')
        with (d/'txrx.csv').open() as stream:
            target = next(r for r in csv.DictReader(stream) if int(r['id'])==ident)
        row = measured(d)
        row.update(source_case=case.as_posix(),request_uuid=uuid,request_id=ident,
                   request_ms=(int(target['rx_ns'])-int(target['capture_ns']))/1e6,
                   first_business_rx_g=bench['first_receipt_ns']/NS)
        rows.append(row)
    proof = outage(directory/'off')
    write(directory/'comparison.csv',rows)
    with (directory/'outage.json').open('x') as out:
        json.dump(proof,out,indent=2)
    return rows


def main():
    dirs = [BASE/'load01'/f'load:{x}' for x in (0,40,80,120,160,240)]
    dirs.extend(BASE/'signal01'/name for name in ('good','poor',*(f'attenuation:{v}' for v in (10,12,14,15,16,17))))
    dirs.extend(BASE/'signal02'/f'attenuation:{v}' for v in (17.5,18,18.5))
    dirs.append(BASE/'final01/weak')
    reference = read(BASE/'signal01/attenuation:16/summary.json')
    if dict(reference,mode='weak')!=read(dirs[-1]/'summary.json'):
        raise ValueError('Weak mode differs from the 16 dB step')
    rows = [measured(d) for d in dirs]
    if len({(r['seed'],r['offered_bytes'],r['offered']) for r in rows if not r['error']})!=1:
        raise ValueError('Unequal test inputs')
    radio = [r for m in (3,7,9) for r in probes(BASE/'probe01'/f'mcs:{m}')]
    if len(radio)!=27:
        raise ValueError('Incomplete size, rate or distance grid')
    muted = outage(BASE/'probe01/off')
    write(BASE/'bench.csv',rows)
    write(BASE/'phy.csv',radio)
    with (BASE/'outage.json').open('x') as stream:
        json.dump(muted,stream,indent=2)
    print('Cases:',len(rows),'PHY checks:',len(radio),'outage:',muted)


if __name__=='__main__':
    main()
