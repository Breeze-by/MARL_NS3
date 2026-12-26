"""Age observations for the isolated simulation study. Keep transport proofs intact."""
from tools.tb_comm import limits
from tools.tb_comm.limits import install_audit as study_install, evidence as study_evidence
from .robot import usable


def install_observer(observer):
    import peer_keepout as peer

    original = observer.sim_peer_error
    ready = observer.ready

    def sim_peer_error(self):
        state = self.peer_state
        if (self.phase!='autonomous_exploration' or not self.peer_guard or not self.integer_sim_receipt
                or self.sim is None or self.peer_received_sim_ns is None or not usable(peer,state,self.sim)):
            return original(self)
        now = self.get_clock().now().nanoseconds
        gap = now-self.peer_received_sim_ns
        if gap<0:
            return 'peer receipt clock rollback'
        if gap>self.peer_heartbeat_limit_ns or not peer.state_fresh(state,self.sim):
            if getattr(self,'hold_observed_sequence',None)!=state['sequence']:
                self.hold_observed_sequence = state['sequence']
                self.event('hold_observer_peer',sequence=state['sequence'],receipt_ns=self.peer_received_sim_ns,
                           now_ns=now,generated_sim=state['generated_sim'],odom_stamps=state['odom_stamps'],
                           correction_stamps=state['correction_stamps'])
        return None

    def check_ready(self):
        missing = ready(self)
        key = 'merge_map/map'
        if self.phase=='autonomous_exploration' and key in missing and key in self.latest:
            if getattr(self,'hold_merged_receipt',None)!=self.latest[key]:
                self.hold_merged_receipt = self.latest[key]
                self.event('hold_observer_merge_map',receipt_monotonic=self.latest[key])
            missing.remove(key)
        return missing

    observer.sim_peer_error = sim_peer_error
    observer.ready = check_ready


def install_audit():
    """Apply the same PID, configuration, ordering and completeness checks as tb_comm."""
    from tools.tb_t98 import gateway_audit
    # Count aged bridge deliveries after G20. Keep the original startup rejection.
    install = limits.with_limits(study_install,[
        ('if odom > 1.40+1e-6 or correction > 1.55+1e-6:',"""if odom > 1.40+1e-6 or correction > 1.55+1e-6:
                    phases[when]['over_study_source_age'] += 1
                if stamp < 20_000_000_000 and (odom > 1.40+1e-6 or correction > 1.55+1e-6):""")])
    install()
    original = gateway_audit.check_masks

    def check(case,gateway,queue,session,ports,continuity):
        masks = original(case,gateway,queue,session,ports,continuity)
        continuity['stale_readiness'] = [e for e in gateway['action_reliability']['C']['events']
                                         if e['kind']=='stale_readiness']
        continuity['stale_guard'] = {robot:[e for e in guard['events']
                                            if e['kind'] in ('stale_health','stale_mask')]
                                     for robot,guard in gateway['guards'].items()}
        return masks

    gateway_audit.check_masks = check


def evidence(case,audit):
    from tools.exp02.analyze import jsonl
    collect = limits.with_limits(study_evidence,[(" or row['max_ns'] > MASK_NS",'')])
    data = collect(case,audit)
    continuity = audit['gateway']['continuity']
    data['bridge_source_over_study'] = {r:v['phases']['autonomy'].get('over_study_source_age',0)
                                        for r,v in continuity['masks'].items()}
    data['observer_held'] = [event for event in jsonl(case/'events.jsonl')
                             if event['kind'] in ('hold_observer_peer','hold_observer_merge_map')]
    data['stale_motion_mask'] = {}
    for robot,entry in audit['gateway']['robots'].items():
        events = [e for e in entry['ports']['motion']['events'] if e['kind']=='stale_motion_mask']
        if data['robot_mask_age'][robot]['max_ns']>limits.MASK_NS and not events:
            raise ValueError(f'{robot}: missing aged mask evidence')
        data['stale_motion_mask'][robot] = events
    return data
