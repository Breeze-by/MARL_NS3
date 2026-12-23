"""Lossless in-place storage for closed run artifacts and non-overwriting recovery."""
from collections import Counter
import argparse
import fcntl
import json
import os
from pathlib import Path
import stat
import subprocess
import tempfile


REPO = Path(__file__).resolve().parents[1]
LOW = ['ionice', '-c', '3', 'nice', '-n', '15']
ZSTD = [*LOW, 'zstd', '-q', '--single-thread', '-c']


def tracked_paths():
    """Repository-relative names. Never use an index-writing Git command."""
    output = subprocess.check_output(['git', '--no-optional-locks', 'ls-files', '-z'], cwd=REPO)
    return set(os.fsdecode(output).split('\0')) - {''}


def open_files():
    """One snapshot per selection, including other runs under this account."""
    opened = set()
    with os.scandir('/proc') as processes:
        for proc in processes:
            if not proc.name.isdecimal():
                continue
            try:
                with os.scandir(proc.path + '/fd') as files:
                    for entry in files:
                        try:
                            target = os.readlink(entry.path)
                        except FileNotFoundError:
                            continue
                        if target.startswith(str(REPO) + '/'):
                            opened.add(target)
            except (FileNotFoundError, PermissionError):
                # Exited tasks and protected processes outside this account.
                continue
    return opened


def run_path(path):
    path = REPO / path
    rel = path.relative_to(REPO)
    if (not rel.parts or '..' in rel.parts or (rel.parts[0] != 'local-runs' and not (
            rel.parts[0] in ('net01d', 'net01e') and {'runs', 'gz-runs'}.intersection(rel.parts[1:-1])))):
        raise ValueError(f'Outside run storage: {path}')
    if path.parent.resolve(strict=True) != path.parent:
        raise ValueError(f'Linked parent: {path}')
    return path


def regular(info):
    return stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and info.st_uid == os.getuid()


def identity(info):
    return (info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns, info.st_ctime_ns)


def _verify(compressed, original):
    """Compare the complete decode stream with the pinned original file."""
    compressed.seek(0)
    original.seek(0)
    with subprocess.Popen([*ZSTD, '-d'], stdin=compressed, stdout=subprocess.PIPE) as decoder:
        try:
            fd = original.fileno()
            result = subprocess.run([*LOW, 'cmp', '-s', '-', f'/proc/self/fd/{fd}'],
                                    stdin=decoder.stdout, pass_fds=(fd,))
        finally:
            decoder.stdout.close()
        code = decoder.wait()
    if result.returncode or code:
        raise RuntimeError(f'Lossless check failed: zstd={code}, cmp={result.returncode}')


def _check_database(path):
    if path.suffix == '.db3' and (os.path.lexists(path.parent/'.lock') or any(
            os.path.lexists(str(path) + tail) for tail in ('-wal', '-shm', '-journal', '.lock'))):
        raise RuntimeError(f'Database has a live or unclean sidecar: {path}')


def _unchanged(path, expected):
    if identity(path.lstat()) != identity(expected):
        raise RuntimeError(f'File changed during conversion: {path}')
    _check_database(path)


def _convert(path, restore, tracked, busy):
    src = run_path(path)
    if (src.suffix == '.zst') != restore:
        raise ValueError(f'Unexpected archive suffix: {src}')
    raw, packed = (src.with_suffix(''), src) if restore else (src, Path(str(src) + '.zst'))
    dst = raw if restore else packed
    names = dict(path=str(raw.relative_to(REPO)), archive=str(packed.relative_to(REPO)))
    if set(names.values()) & tracked or str(src) in busy:
        raise ValueError(f'Busy or Git-tracked: {src}')
    st = src.lstat()
    if not regular(st):
        raise ValueError(f'Expected a single owned regular file: {src}')
    before = st.st_blocks * 512
    row = dict(**names, before_bytes=before, after_bytes=before, mtime_ns=st.st_mtime_ns)
    if os.path.lexists(dst):
        return dict(row, status='exists')
    _unchanged(src, st)
    if restore:
        _check_database(raw)
    with open(src, 'rb', opener=lambda p, flags: os.open(p, flags | os.O_NOFOLLOW | os.O_NONBLOCK)) as original:
        if identity(os.fstat(original.fileno())) != identity(st):
            raise RuntimeError(f'Source replaced before open: {src}')
        fcntl.flock(original, fcntl.LOCK_EX | fcntl.LOCK_NB)
        directory = os.open(src.parent, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
        try:
            with tempfile.NamedTemporaryFile(dir=src.parent, prefix='.archive-', delete=False) as output:
                temp = Path(output.name)
                try:
                    subprocess.run([*ZSTD, '-d' if restore else '-3'], stdin=original,
                                   stdout=output, check=True)
                    if not restore:
                        _verify(output, original)
                    if os.fstat(output.fileno()).st_gid != st.st_gid:
                        os.fchown(output.fileno(), -1, st.st_gid)
                    os.fchmod(output.fileno(), stat.S_IMODE(st.st_mode))
                    os.utime(output.fileno(), ns=(st.st_atime_ns, st.st_mtime_ns))
                    os.fsync(output.fileno())
                    if not restore and os.fstat(output.fileno()).st_blocks * 512 >= before:
                        return dict(row, status='retained')
                    _unchanged(src, st)
                    if restore:
                        _check_database(raw)
                    # A link publishes the fully written inode only if dst is
                    # absent. Neither conversion replaces an existing file.
                    os.link(temp, dst, follow_symlinks=False)
                finally:
                    temp.unlink()
                os.fsync(directory)
                published = os.fstat(output.fileno())
                _unchanged(dst, published)
                _unchanged(src, st)
                if not restore:
                    src.unlink()
                    os.fsync(directory)
                return dict(row, status='restored' if restore else 'archived',
                            original_bytes=published.st_size if restore else st.st_size,
                            after_bytes=published.st_blocks*512 + (before if restore else 0))
        finally:
            os.close(directory)


def archive_file(path: Path):
    """Archive one already-selected, closed file. Do not overwrite or expand it."""
    return _convert(path, False, tracked_paths(), open_files())


def restore_file(path: Path):
    """Restore a .zst beside its archive, retaining the archive itself."""
    return _convert(path, True, tracked_paths(), open_files())


def archive_files(paths, journal):
    """Archive a vetted selection, appending one durable receipt per file."""
    journal = run_path(journal)
    tracked, busy = tracked_paths(), open_files()
    if journal.suffix != '.jsonl' or str(journal.relative_to(REPO)) in tracked:
        raise ValueError(f'Expected an untracked archive journal: {journal}')
    counts = Counter()
    before = after = 0
    with open(journal, 'a', opener=lambda p, flags: os.open(p, flags | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)) as log:
        if not regular(os.fstat(log.fileno())):
            raise ValueError(f'Invalid archive journal: {journal}')
        fcntl.flock(log, fcntl.LOCK_EX | fcntl.LOCK_NB)
        busy.add(str(journal))
        for path in paths:
            try:
                row = _convert(path, False, tracked, busy)
            except Exception as error:
                print(json.dumps(dict(path=str(path), status='error', error=str(error))), file=log, flush=True)
                os.fsync(log.fileno())
                raise
            print(json.dumps(row), file=log, flush=True)
            os.fsync(log.fileno())
            counts[row['status']] += 1
            before += row['before_bytes']
            after += row['after_bytes']
    return dict(counts=dict(counts), before_bytes=before, after_bytes=after)


def restore_paths(path):
    """Expand a .zst, a run directory with adjacent outputs, or a JSONL journal."""
    path = run_path(path)
    if path.is_symlink():
        raise ValueError(f'Linked recovery target: {path}')
    if path.is_dir():
        # Walk physical outputs only. A case may expose the same controller
        # and map traces through symlinks to its isolated endpoint.
        for folder, _, names in os.walk(path, followlinks=False):
            for name in sorted(names):
                if name.endswith('.zst') and not (Path(folder)/name).is_symlink():
                    yield Path(folder)/name
        network = path.with_name(path.name + '.network')
        if not network.is_symlink() and network.is_dir():
            for folder in (network, network/'native'):
                if not folder.is_symlink():
                    yield from sorted(p for p in folder.glob('*.zst') if not p.is_symlink())
        observer = path.parent / 'observe'
        if not observer.is_symlink() and observer.is_dir():
            for item in sorted(observer.iterdir()):
                if item.name.startswith(path.name + '.') and item.suffix == '.zst' and not item.is_symlink():
                    yield item
    elif path.suffix == '.jsonl' and regular(path.lstat()):
        with path.open() as stream:
            for line in stream:
                row = json.loads(line)
                if row['status'] == 'archived':
                    yield run_path(row['archive'])
    elif path.suffix == '.zst':
        yield path
    else:
        raise ValueError(f'Expected archive, run directory, or journal: {path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    restore = parser.add_subparsers(required=True).add_parser('restore')
    restore.add_argument('target', type=Path, help='A .zst, run directory, or archive journal')
    args = parser.parse_args()
    tracked, busy = tracked_paths(), open_files()
    for path in restore_paths(args.target):
        print(json.dumps(_convert(path, True, tracked, busy)), flush=True)


if __name__ == '__main__':
    main()
