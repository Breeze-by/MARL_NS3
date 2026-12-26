"""Use the normal hold-policy gateway with its task-specific dual-AP worker."""
from pathlib import Path
import sys

sys.path.insert(1,str(Path(__file__).resolve().parents[2]))
from tools.tb_hold import hold_gateway
from tools.tb_roam import study


if __name__=='__main__':
    study.install()
    raise SystemExit(hold_gateway.main())
