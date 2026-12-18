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
        return maps_hq.main()


if __name__ == '__main__':
    main()
