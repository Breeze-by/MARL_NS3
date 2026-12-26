"""Build a new two-AP worker against the same bound ns-3.40 library set."""
from pathlib import Path
import subprocess

from tools.tb_comm.limits import replace_once
from tools.tb_wifi import radio


HERE = Path(__file__).resolve().parent
DEV = radio.ROOT/'local-runs/tbroam25dev'
BUILD = DEV/'v2'
WORKER = BUILD/'native/wifi-link'


def build():
    BUILD.mkdir(parents=True)
    src = Path(radio.__file__).parent
    subprocess.run(['patch','--batch','--fuzz=0','-o',BUILD/'wifi-link.cc',
                    src/'wifi-link.cc',HERE/'dual-ap.patch'],check=True)
    recipe = replace_once((src/'build.sh').read_text(),'$here/../..','$here/../../..')
    (BUILD/'build.sh').write_text(recipe)
    subprocess.run(['bash',BUILD/'build.sh',WORKER.parent],check=True)


if __name__=='__main__':
    build()
