"""Run the Waffle EXP-05 map selector on F0 or the EXP-04 wavefronts."""
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.exp05 import maps_hq


def main():
    ready = json.loads(Path(os.environ['EXP02_READY']).read_text())
    config = ready['exp05_maps']
    frontier = config['frontier_variant']
    if (ready['exp02']['phase'] != 'tb_compare' or config['coordination_variant'] != 'C0'
            or frontier not in ('F0', 'F1')):
        raise ValueError('Expected a sealed Waffle F0/F1 comparison with C0')

    # maps_hq checks the complete order, map, session and A0–A3 variant.
    if frontier == 'F0':
        return maps_hq.main()

    import route_admission
    from tools.exp04 import adapter

    install_c0 = route_admission.install_allocator

    def install(allocator):
        install_c0(allocator)
        adapter.install_allocator(allocator, 'F1')

    # EXP-02 imports this installer at startup, before candidate_clearance.
    with patch.object(route_admission, 'install_allocator', install):
        if ready.get('tb_t98', {}).get('motion_revision') == 'waffle-safe-v1':
            import active_route_guard
            import fixed_startup
            from tools.tb_t98.cadence import HQ_REVISION, contract
            from tools.tb_t98.hq_safety import install_hq, map_headquarters

            original_startup = fixed_startup.install_startup_gate

            def startup(node, profile):
                timing = contract(profile['startup_contract'], ready['tb_t98']['decision_period_s'])
                return original_startup(node, dict(profile, startup_contract=timing))

            with (patch.object(active_route_guard, 'install_active_route_guard', install_hq),
                  patch.object(fixed_startup, 'install_startup_gate', startup)):
                if 'hq_revision' not in ready['tb_t98']:
                    return maps_hq.main()
                if ready['tb_t98']['hq_revision'] != HQ_REVISION:
                    raise ValueError('Unknown Waffle HQ revision')
                import consumer_trace
                with patch.object(consumer_trace, 'traced_headquarters', map_headquarters):
                    return maps_hq.main()
        return maps_hq.main()


if __name__ == '__main__':
    main()
