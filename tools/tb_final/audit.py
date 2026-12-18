"""Use the unchanged Waffle audit with the final experiment's IDs and input bindings."""
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from tools.tb_compare import audit, prepare
from tools.tb_final.batch import REPO, condition, sources


def main():
    # Both sides run with the same arm definitions; only the child imports ROS.
    if '--evaluate' in sys.argv:
        with patch.multiple(prepare, condition=condition, sources=sources):
            audit.main()
        return
    case = Path(sys.argv[1]).resolve().relative_to(REPO)
    audit.check_exit(case)
    analysis = case.parent / f'analysis-{case.name}'
    if not (analysis/'summary.json').exists():
        subprocess.run([sys.executable, '-B', 'tools/exp02/analyze.py', '--run', case,
                        '--calibration', 'local-runs/e02cal/run-20261210-140904/summary.json',
                        '--output', analysis], cwd=REPO, check=True)
    subprocess.run(['bash', 'net01/ros-python.sh', '-m', 'tools.tb_final.audit',
                    '--evaluate', case], cwd=REPO, check=True)


if __name__ == '__main__':
    main()
