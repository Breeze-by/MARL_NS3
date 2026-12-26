"""Bind the dual-AP worker only in the three processes of a roaming order."""
from unittest.mock import patch

from tools.tb_comm.limits import with_limits
from tools.tb_wifi import audit as wifi_audit, evidence, radio
from tools.tb_wifi.audit import verify as wifi_verify
from . import audit, build


def install():
    radio.ONLINE_VARIANTS = audit.PROFILES
    radio.ONLINE_MODES = tuple(audit.PROFILES)
    radio.ONLINE_EXE = build.WORKER


def verify(case,mode,seed):
    # Node 4 now carries business via a second AP, not independent UDP.
    counters = with_limits(evidence.radio,[
        ('devices = [rows[i] for i in range(4)]','devices = list(rows.values())'),
        ("interference_air_ns=int(rows[4]['tx_air_ns'])","interference_air_ns=0")])
    timing = wifi_audit.timing

    def timed(directory,frames,end_ns,native):
        result = timing(directory,frames,end_ns,native)
        roaming = audit.verify(directory,mode,end_ns)
        for robot in roaming['robots'].values():
            for direction in ('up','down'):
                for when in ('before','first_after','after','fresh'):
                    item = robot[direction][when]
                    row = frames[item['id']-1]
                    item.update(wifi_step_ns=row['wifi_step_ns'],release_sim_ns=row['release_sim_ns'])
        return dict(result,roam=roaming)

    with (patch.object(evidence,'radio',counters),
          patch.object(wifi_audit,'timing',timed)):
        result = wifi_verify(case,mode,seed)
    result['air']['scope'] = ('MR3 through both APs and three STAs, no UDP source. '
                              'R92 G20 until autonomy end. PCAP includes 3s preflight. '
                              'Roaming air samples are measured in G26–45.')
    return result
