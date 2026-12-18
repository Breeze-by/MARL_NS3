"""EXP-08 F1 HQ with unchanged EXP-05 selection and controlled C1/C2 dispatch."""
import os
from pathlib import Path
import sys
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from tools.exp05 import maps_hq
from tools.exp08 import coordinator
from tools.exp08.explore_config import case_config


def main():
    import fixed_startup
    import route_admission
    from tools.exp04 import adapter

    _, session, variant = case_config(os.environ)
    install_c0 = route_admission.install_allocator
    install_startup = fixed_startup.install_startup_gate

    def allocator(cls):
        install_c0(cls)
        adapter.install_allocator(cls,'F1')

    def startup(node, profile):
        result = install_startup(node,profile)
        coordinator.install(node,result,session,variant)
        return result

    with (patch.object(route_admission,'install_allocator',allocator),
          patch.object(fixed_startup,'install_startup_gate',startup)):
        return maps_hq.main()


if __name__ == '__main__':
    main()
