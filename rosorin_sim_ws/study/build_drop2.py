"""Build an independent ns-3 worker with the original burst on AP ↔ tb2 only."""
from pathlib import Path
import sys
import shutil
import subprocess


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO


def main():
    runs = REPO / 'local-runs'
    template = runs / 'tbhold24dev'
    dest = runs / 'rosodrop01'
    text = (template/'wifi-link.cc').read_text()
    original = 'for (int i=1;i<=PEERS;++i) attenuation->SetLoss(positions[0],positions[i],db,true);'
    if text.count(original) != 1:
        raise ValueError('Unexpected attenuation loop in tbhold24dev')
    scoped = original.replace(' attenuation->', '\n        if (mode!="burst" || i==2) attenuation->')
    dest.mkdir()
    (dest/'wifi-link.cc').write_text(text.replace(original, scoped))
    shutil.copy2(template/'build.sh', dest/'build.sh')
    subprocess.run(['bash', 'build.sh', str(dest/'native')], cwd=dest, check=True)


if __name__ == '__main__':
    main()
