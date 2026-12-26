"""Robot port selection before R92 publication. No edits to local ROS messages."""
from collections import Counter
import json

from tools.tb_t98.motion import START_NS


WHEELS = {('base_link','wheel_left_link'),('base_link','wheel_right_link')}
PERIOD_NS = 100_000_000
PROFILES = ('compact','light')


def contract(profile):
    if profile not in PROFILES:
        raise ValueError('Unknown uplink profile')
    return dict(id='waffle-timed-uplink-v1',profile=profile,clock='robot_port_motion_sim_ns',
                period_ns=PERIOD_NS,wheel_edges=[list(e) for e in sorted(WHEELS)],
                filter_enabled=profile=='light',timing=True)


class FeedbackClock:
    """Only current-owner samples advance the timer, independently for each car."""
    def __init__(self):
        self.uuid = None

    def classify(self,now,uuid,owner,recoveries):
        if uuid!=owner:
            return 'not_owner'
        if uuid!=self.uuid:
            reason = 'first'
        elif recoveries!=self.recoveries:
            reason = 'recovery'
        elif now-self.last_ns>=PERIOD_NS:
            reason = 'period'
        else:
            return 'throttled'
        self.uuid,self.recoveries,self.last_ns = uuid,recoveries,now
        return reason


class Uplink:
    def __init__(self,profile):
        self.enabled = contract(profile)['filter_enabled']
        self.clock = FeedbackClock()
        self.records = dict(tf=[],feedback=[])

    def log(self,kind,record,skip):
        # True is set by the bridge only after publish() returns.
        drop = self.enabled and skip
        record.append(False if drop else None)
        self.records[kind].append(record)
        return None if drop else record

    def tf(self,now,transforms):
        wheels = sum((t.header.frame_id,t.child_frame_id) in WHEELS for t in transforms)
        return self.log('tf',[now,len(transforms),wheels],wheels==len(transforms))

    def feedback(self,now,owner,uuid,recoveries):
        reason = self.clock.classify(now,uuid,owner,recoveries)
        return self.log('feedback',[now,uuid,owner,recoveries,reason],
                        reason in ('throttled','not_owner'))


def save(directory,session,profile,ports):
    data = dict(session=session,contract=contract(profile),
                tf_fields=['sim_ns','edge_count','wheel_edges','published'],
                feedback_fields=['sim_ns','uuid','owner','recoveries','reason','published'],
                robots={robot:port.uplink.records for robot,port in ports.items()})
    with (directory/'light-uplink.json').open('x') as stream:
        json.dump(data,stream,separators=(',',':'))


def verify(case,profile,end_ns):
    data = json.loads((case/'light-uplink.json').read_bytes())
    ports = json.loads((case/'robot-ports.json').read_bytes())
    if (data['contract']!=contract(profile) or data['session']!=ports['session_id']
            or data['robots'].keys()!=ports['robots'].keys()):
        raise ValueError('Unmatched robot port selection records')
    output = dict(profile=profile,robots={},all_phases={},
                  scope='Robot-side uplink candidates at the local simulation clock in [G20,end). '
                        'all_phases includes startup and closure. Reasons on compact are observational.')
    for robot,log in data['robots'].items():
        port = ports['robots'][robot]
        owners = {e['uuid'] for e in port['motion']['events'] if e['kind']=='pending'}
        clock = FeedbackClock()
        output['robots'][robot] = {}
        output['all_phases'][robot] = {}
        for kind,topic,reasons in (
                ('tf','tf',('wheels_only','mixed','other')),
                ('feedback','navigate_to_pose/_action/feedback',
                 ('first','recovery','period','throttled','not_owner'))):
            counts = Counter(dict.fromkeys(('arrived','filtered','published',*reasons),0))
            published = 0
            for stamp,*fields,sent in log[kind]:
                if kind=='tf':
                    edges,wheels = fields
                    reason = 'wheels_only' if edges==wheels else 'mixed' if wheels else 'other'
                else:
                    uid,owner,recoveries,reported = fields
                    reason = clock.classify(stamp,uid,owner,recoveries)
                    if reason!=reported or (owner is not None and owner not in owners):
                        raise ValueError(f'{robot}: inconsistent feedback owner or cadence')
                skip = profile=='light' and reason in ('wheels_only','not_owner','throttled')
                if sent is not (not skip):
                    raise ValueError(f'{robot}: unexpected {kind} disposition')
                published += sent
                if stamp is not None and START_NS<=stamp<end_ns:
                    counts.update(arrived=1,published=sent,filtered=not sent)
                    counts[reason] += 1
            if (published!=port['to_sim'][f'/{robot}/{topic}']
                    or kind=='feedback' and published!=len(port['feedback_publications'])):
                raise ValueError(f'{robot}: {kind} publication count mismatch')
            n = len(log[kind])
            output['all_phases'][robot][kind] = dict(arrived=n,filtered=n-published,published=published)
            output['robots'][robot][kind] = dict(counts)
    return output
