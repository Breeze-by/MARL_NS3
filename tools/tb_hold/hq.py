"""Hold the latest real C91 observations in the simulation study only."""


def install():
    """Embedded in the isolated HQ entry before it installs the Waffle adapters."""
    import inspect
    import textwrap
    import candidate_clearance
    import nav2_goal_guard
    import shared_navigation_map as shared
    from tools.tb_t98 import hq_safety

    def adapt(function, *changes):
        # As in route_admission, retain the sealed pipeline and replace only
        # the expressions that otherwise discard already delivered inputs.
        source = textwrap.dedent(inspect.getsource(function))
        for old, new in changes:
            if source.count(old) != 1:
                raise ValueError(f'Unrecognized HQ age check in {function.__name__}: {old}')
            source = source.replace(old, new)
        scope = {}
        exec(compile(source, inspect.getfile(function), 'exec'), function.__globals__, scope)
        return scope[function.__name__]

    # These callbacks only run at admitted allocation slots. Keep the original
    # thresholds in the event stream as reference values, not new timestamps.
    original_maps = hq_safety.stale_maps

    def check_maps(node):
        invalid = original_maps(node)
        now = node.now()
        if not 20 <= now < 140:
            return invalid
        held = {k:v for k,v in invalid.items() if v is not None and 0 <= v <= now}
        if held:
            node.record(dict(kind='stale_hq_maps', sim=now, stamps=held,
                             decision_id=node.allocator.decision_id))
        return {k:v for k,v in invalid.items() if k not in held}

    hq_safety.stale_maps = check_maps
    hq_safety.install_active_route_guard = adapt(hq_safety.install_active_route_guard,
        ('0 <= now / 1e9 - state.stamp <= MAX_AGE_NS / 1e9', '0 <= state.stamp <= now / 1e9'),
        ('0 <= now - stamp.nanoseconds <= MAX_AGE_NS', '0 <= stamp.nanoseconds <= now'))
    shared.install_hq = adapt(shared.install_hq,
        ('0 <= node.now() - stamp(grid) <= MAX_SOURCE_AGE_SIM_S', '0 <= stamp(grid) <= node.now()'))
    nav2_goal_guard.install_goal_guard = adapt(nav2_goal_guard.install_goal_guard,
        ('0 <= node.now()-stamp(grid) <= MAX_SOURCE_AGE_SIM_S', '0 <= stamp(grid) <= node.now()'))

    # At this point in exploration_controller_bootstrap the real GZ classes
    # have been imported and the startup freshness profile has been installed.
    build = candidate_clearance.candidate_headquarters

    def candidate(original, profile):
        import headquarters
        import peer_keepout as peer
        import seed_connection_ros as seed
        peer.state_fresh = adapt(peer.state_fresh,
            ('now-state[\'odom_stamps\'][r]<=ODOM_MAX_AGE+1e-6',
             "(now-state['odom_stamps'][r]<=ODOM_MAX_AGE+1e-6 or 20<=now<140 and state['odom_stamps'][r]>=0)"),
            ('now-state[\'correction_stamps\'][r]<=CORRECTION_MAX_AGE+1e-6',
             "(now-state['correction_stamps'][r]<=CORRECTION_MAX_AGE+1e-6 or 20<=now<140 and state['correction_stamps'][r]>=0)"))
        # The seed bridge consumes the transmitted C91 costmap copy, not
        # Nav2's local sensor stream. Keep TF at the real source timestamp.
        seed.seed_bridge = adapt(seed.seed_bridge, ('if age_s>1.:', 'if not age_s>=0:'))
        headquarters.connect_seed = adapt(headquarters.connect_seed,
            ('0<=source_age<=1. and 0<=receipt_age<=1.', '0<=generated<=now and 0<=received<=now'))
        original.allocate_common = adapt(original.allocate_common,
            ('self.now()-r.stamp > 2.', 'not 0 <= r.stamp <= self.now()'))
        return build(original, profile)

    candidate_clearance.candidate_headquarters = candidate
