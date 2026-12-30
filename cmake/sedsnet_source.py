"""Select an online development branch or the last usable on-disk SEDSnet without editing it."""
import argparse
from contextlib import contextmanager
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time

# Anything this selector finds in its cache that predates this process (or the
# end of one of its own killed fetches) cannot belong to a live fetch: all
# selections of one cache are serialised by SELECT_LOCK.
PROCESS_START = time.time()
backoff_sleep = time.sleep  # Seam for tests; never patch the global time.sleep.
UPSTREAM = 'upstream.git'
SELECT_LOCK = '.select.lock'
# Lock files a killed `git fetch --depth=1` can leave in the bare object store.
GIT_LOCKS = ('shallow.lock', 'packed-refs.lock', 'config.lock', 'HEAD.lock', 'FETCH_HEAD.lock')
# Failures that retrying cannot fix: a wrong URL, missing branch or denied access.
PERMANENT = re.compile(r'does not appear to be a git repository|repository .*not found|'
                       r"couldn't find remote ref|authentication failed|permission denied|"
                       r'returned error: 40[134]', re.IGNORECASE)


def kill_tree(process):
    if os.name == 'nt':
        subprocess.run(['taskkill', '/F', '/T', '/PID', str(process.pid)],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return
    try:
        os.killpg(process.pid, signal.SIGKILL)  # The group holds only this git and its children.
    except ProcessLookupError:
        pass


def git(*args, timeout=30):
    """Run git; on timeout kill its whole process tree so no helper keeps a cache lock."""
    command = ['git', *map(str, args)]
    with subprocess.Popen(command, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          env={**os.environ, 'GIT_TERMINAL_PROMPT': '0'},
                          start_new_session=os.name != 'nt') as process:
        try:
            stdout, stderr = process.communicate(timeout=timeout)
        except BaseException as error:  # Timeout, or Ctrl-C (git runs in its own session).
            kill_tree(process)
            stdout, stderr = process.communicate()
            if isinstance(error, subprocess.TimeoutExpired):
                raise subprocess.TimeoutExpired(command, timeout, stdout, stderr) from None
            raise
    if process.returncode:
        raise subprocess.CalledProcessError(process.returncode, command, stdout, stderr)
    return subprocess.CompletedProcess(command, 0, stdout, stderr)


def usable(path):
    return all((path / f).is_file() for f in ('CMakeLists.txt', 'Cargo.toml', 'build.rs'))


def owned(cache, path, name):
    """Return `path` only if it is a real entry called `name` inside this selector's cache."""
    root = cache.resolve(strict=True)
    depth = len(root.parts)
    if sys.platform == 'darwin' and root.parts[:2] == ('/', 'private'):
        depth -= 1  # macOS: /tmp, /var and /etc resolve into /private, so /private/tmp is as shallow as /tmp.
    if depth < 3 or root == Path(os.path.expanduser('~')).resolve():
        raise RuntimeError(f'Refusing to clean SEDSnet cache at unsafe location {root}')
    if path.name != name or path.is_symlink():
        raise RuntimeError(f'Refusing to clean unexpected SEDSnet cache entry {path}')
    resolved = path.resolve()
    if resolved.name != name or root not in resolved.parents:
        raise RuntimeError(f'Refusing to clean {resolved}: not inside SEDSnet cache {root}')
    return resolved


def upstream_state(upstream):
    """Classify the bare fetch cache: missing, invalid, empty (no refs) or ok."""
    if not upstream.exists() and not upstream.is_symlink():
        return 'missing'
    if upstream.is_symlink() or not upstream.is_dir() or not all(
            (upstream / name).exists() for name in ('HEAD', 'objects', 'refs')):
        return 'invalid'
    try:
        if git('--git-dir', upstream, 'rev-parse', '--is-bare-repository').stdout.strip() != 'true':
            return 'invalid'
        refs = git('--git-dir', upstream, 'for-each-ref', '--format=%(refname)').stdout.split()
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
        return 'invalid'
    return 'ok' if refs else 'empty'


def has_objects(upstream):
    objects = upstream / 'objects'
    return any((objects / 'pack').glob('*.pack')) or any(
        len(d.name) == 2 and any(d.iterdir()) for d in objects.iterdir() if d.is_dir())


def stale_locks(upstream, quiet_since):
    """Git lock files left by fetches that ended before `quiet_since`."""
    found = []
    for name in GIT_LOCKS:
        lock = upstream / name
        try:
            if lock.is_file() and lock.stat().st_mtime < quiet_since:
                found.append(lock)
        except OSError:
            continue
    return found


def repair_upstream(cache, upstream, quiet_since):
    """Make the bare cache fetchable: drop stale locks, rebuild an empty or broken store."""
    state = upstream_state(upstream)
    if state == 'invalid' or (state == 'empty' and not has_objects(upstream)):
        # Nothing was ever fetched into it (or it is not a repository): an
        # interrupted first fetch. Recreate it rather than fail every configure.
        target = owned(cache, upstream, UPSTREAM)
        print(f'SEDSnet cache {target} is {state}; recreating it.', file=sys.stderr)
        if target.is_dir():
            shutil.rmtree(target)
        else:
            target.unlink()
        state = 'missing'
    if state == 'missing':
        git('init', '--bare', upstream)
        return
    for lock in stale_locks(upstream, quiet_since):
        target = owned(cache, lock, lock.name)
        print(f'Removing stale SEDSnet cache lock {target}', file=sys.stderr)
        target.unlink(missing_ok=True)


@contextmanager
def cache_lock(cache):
    """Serialise selections sharing one cache so a live fetch's locks are never cleared."""
    with (cache / SELECT_LOCK).open('a+b') as handle:
        if os.name == 'nt':
            import msvcrt
            handle.seek(0)
            msvcrt.locking(handle.fileno(), msvcrt.LK_LOCK, 1)
        else:
            import fcntl
            fcntl.flock(handle.fileno(), fcntl.LOCK_EX)
        try:
            yield
        finally:
            if os.name == 'nt':
                handle.seek(0)
                msvcrt.locking(handle.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(handle.fileno(), fcntl.LOCK_UN)


def describe(error):
    if isinstance(error, subprocess.TimeoutExpired):
        return f'TimeoutExpired after {error.timeout:g} s'
    lines = (error.stderr or '').strip().splitlines()
    detail = next((line for line in lines if line.startswith(('fatal:', 'error:'))), lines[-1] if lines else '')
    return f'{type(error).__name__}: {detail}' if detail else type(error).__name__


def fetch(cache, upstream, repository, ref, timeout, attempts, backoff):
    """Fetch `ref` into the bare cache, recovering from interrupted fetches; None if unreachable."""
    quiet_since = PROCESS_START
    for attempt in range(1, attempts + 1):
        try:
            repair_upstream(cache, upstream, quiet_since)
            git('--git-dir', upstream, 'fetch', '--depth=1', '--no-tags', repository,
                f"+refs/heads/{ref}:refs/heads/{ref}", timeout=timeout * min(attempt, 2))
            return git('--git-dir', upstream, 'rev-parse', '--verify', f"refs/heads/{ref}^{{commit}}"
                       ).stdout.strip()
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
            # Our process group is gone now, so whatever it left behind is stale.
            quiet_since = time.time()
            permanent = isinstance(error, subprocess.CalledProcessError) and PERMANENT.search(error.stderr or '')
            if permanent or attempt == attempts:
                print(f'SEDSnet {ref} unavailable; using on-disk fallback ({describe(error)}).',
                      file=sys.stderr)
                return None
            delay = backoff * 2 ** (attempt - 1)
            print(f'SEDSnet {ref} fetch attempt {attempt}/{attempts} failed ({describe(error)}); '
                  f'retrying in {delay:g} s.', file=sys.stderr)
            backoff_sleep(delay)
    return None


def cache_diagnosis(cache, marker):
    notes = []
    if marker.is_file():
        recorded = marker.read_text().strip()
        if recorded and not usable(Path(recorded)):
            notes.append(f'last-source.txt names {recorded}, which is missing or incomplete')
    upstream = cache / UPSTREAM
    state = upstream_state(upstream)
    if state != 'missing':
        notes.append(f'{upstream} is {state}')
    if state in ('ok', 'empty') and stale_locks(upstream, time.time()):
        notes.append('it holds a lock from an interrupted fetch')
    return '; '.join(notes) or 'it holds no fetched source'


def select_source(cache, repository, fallbacks, offline=False, timeout=15, ref="main",
                  attempts=3, backoff=2.0):
    if ref not in ("main", "dev"):
        raise ValueError("SEDSnet ref must be main or dev")
    cache.mkdir(parents=True, exist_ok=True)
    marker = cache / 'last-source.txt'
    candidates = list(fallbacks)
    if marker.is_file() and marker.read_text().strip():
        candidates.insert(0, Path(marker.read_text().strip()))
    upstream = cache / UPSTREAM
    if not offline:
        with cache_lock(cache):
            revision = fetch(cache, upstream, repository, ref, timeout, attempts, backoff)
            if revision:
                destination = cache / revision
                if not destination.exists():
                    # Build preparation modifies Cargo.toml/schema. Keep the upstream
                    # object store pristine and never reset an existing working copy.
                    with tempfile.TemporaryDirectory(prefix='checkout-', dir=cache) as tmp:
                        stage = Path(tmp) / 'source'
                        git('clone', '--shared', '--no-checkout', upstream, stage)
                        git('-C', stage, 'checkout', '--detach', revision)
                        if not usable(stage):
                            raise RuntimeError(f'Fetched {ref} is not a usable SEDSnet source tree')
                        stage.rename(destination)
                marker_tmp = marker.with_suffix('.tmp')
                marker_tmp.write_text(str(destination) + '\n')
                marker_tmp.replace(marker)
                print(f'SEDSnet {ref}: {revision}', file=sys.stderr)
                return destination
    # Previously fetched revisions are complete, pristine-at-fetch copies;
    # consider them (newest first) after the explicit fallbacks.
    fetched = sorted((d for d in cache.iterdir() if d.is_dir() and len(d.name) == 40
                      and all(c in '0123456789abcdef' for c in d.name)),
                     key=lambda d: d.stat().st_mtime, reverse=True)
    seen = set()
    for source in [*candidates, *fetched]:
        if str(source) in seen:
            continue
        seen.add(str(source))
        if usable(source):
            try:
                revision = git('-C', source, 'rev-parse', 'HEAD').stdout.strip()
            except subprocess.CalledProcessError:
                revision = 'vendored source (no Git revision)'
            print(f'SEDSnet offline/local: {source} [{revision}]', file=sys.stderr)
            return source
    if offline:
        raise RuntimeError(
            f'No usable SEDSnet source is available on disk for offline mode: SEDSnet cache {cache}: '
            f'{cache_diagnosis(cache, marker)}. Configure once online (without SEDSNET_OFFLINE / '
            '--sedsnet-offline) to fetch main, or set FETCHCONTENT_SOURCE_DIR_SEDSNET to an existing '
            'source checkout.')
    raise RuntimeError('No usable SEDSnet source is available on disk. Connect once to fetch main, '
                       'or set FETCHCONTENT_SOURCE_DIR_SEDSNET to an existing source checkout.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache', type=Path, required=True)
    parser.add_argument('--repository', required=True)
    parser.add_argument('--fallback', action='append', default=[], type=Path)
    parser.add_argument('--offline', action='store_true')
    parser.add_argument('--ref', choices=('main', 'dev'), default='main')
    args = parser.parse_args()
    try:
        print(select_source(args.cache.resolve(), args.repository, args.fallback, args.offline, ref=args.ref))
    except (RuntimeError, OSError, subprocess.SubprocessError) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
