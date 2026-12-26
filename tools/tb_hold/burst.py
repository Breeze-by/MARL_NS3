"""One temporary propagation change on the simulation-only hold arm."""
from collections import Counter
import csv
import math
from pathlib import Path
import subprocess

from tools.tb_comm.limits import replace_once
from tools.tb_wifi import audit, evidence, radio


DEV = radio.ROOT/'local-runs/tbhold24dev'
START = 25_500_000_000
END = 26_300_000_000
LOSS = 160
PROFILE = dict(burst_start_ns=START,burst_end_ns=END,burst_loss_db=LOSS)


def build():
    """Compile a new executable. Keep the historical and online builds intact."""
    DEV.mkdir()
    src = Path(radio.__file__).parent
    code = (src/'wifi-link.cc').read_text()
    code = replace_once(code,'if(setting=="poor") loadMbps=120;',
                        'if(setting=="burst") return;\n    if(setting=="poor") loadMbps=120;')
    code = replace_once(code,'    if(loadMbps) Simulator::Schedule(NanoSeconds(OFFSET+START),noise);',
        f'''    if(mode=="burst") {{
        Simulator::Schedule(NanoSeconds(OFFSET+{START}LL),&pathLoss,{LOSS}.0);
        Simulator::Schedule(NanoSeconds(OFFSET+{END}LL),&pathLoss,0.0);
    }}
    if(loadMbps) Simulator::Schedule(NanoSeconds(OFFSET+START),noise);''')
    code = replace_once(code,'void pathLoss(double db) {','''void pathLoss(double db) {
    if(mode=="burst") Event("BurstLossDb",0).emit(std::to_string(db));''')
    (DEV/'wifi-link.cc').write_text(code)
    (DEV/'build.sh').write_bytes((src/'build.sh').read_bytes())
    subprocess.run(['bash',DEV/'build.sh',DEV/'native'],check=True)


def check_burst(directory):
    """Verify actual callbacks and the measured AP/car channel in both directions."""
    events = []
    counts = Counter()
    with (directory/'trace.csv').open() as stream:
        rows = csv.reader(stream)
        columns = next(rows)
        for raw in rows:
            if raw[2] not in ('Channel','BurstLossDb'):
                continue
            row = dict(zip(columns,raw,strict=True))
            stamp = int(row['g_ns'])
            if row['event']=='BurstLossDb':
                events.append((stamp,float(row['detail'])))
                continue
            fields = evidence.fields(row['detail'])
            src,dst = int(row['node']),int(fields['dst'])
            if (src and dst) or max(src,dst)>3:
                continue
            phase = 'before' if stamp<START else 'during' if stamp<END else 'after'
            expected = 16-46.78453768787386-20*math.log10(float(fields['distance_m']))
            if phase=='during':
                expected -= LOSS
            if not math.isclose(float(row['power_dbm']),expected,abs_tol=.01):
                raise ValueError(f'Unexpected channel loss {src}->{dst} at {stamp}')
            counts[f'{phase}_{src}_{dst}'] += 1
    if events!=[(START,LOSS),(END,0)] or len(counts)!=18:
        raise ValueError('Missing burst transitions or bidirectional propagation witnesses')
    return dict(events=events,channel_samples=counts)


def install():
    """Call only in the hold burst order, for planning, runtime and evaluation."""
    radio.ONLINE_VARIANTS['burst'] = PROFILE
    radio.ONLINE_MODES = (*radio.MODES,*radio.ONLINE_VARIANTS)
    # The imported profile and artifact functions read these same module globals.
    radio.ONLINE_EXE = DEV/'native/wifi-link'
    verify = audit.verify

    def verify_burst(case,mode,seed):
        result = verify(case,mode,seed)
        result['burst'] = check_burst(Path(case)/'wifi')
        return result

    audit.verify = verify_burst


if __name__=='__main__':
    build()
