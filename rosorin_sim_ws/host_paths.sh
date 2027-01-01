# Shared by the host wrappers, regardless of the caller's working directory.
mapfile -t roots < <(/usr/bin/python3 -B "$(dirname "${BASH_SOURCE[0]}")/host_paths.py")
ws=${roots[0]}
repo=${roots[1]}
base=${roots[2]}
