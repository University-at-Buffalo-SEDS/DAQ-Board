"""Exercise real Git updates and offline fallback without internet or hardware."""
import importlib.util
import os
from pathlib import Path
import subprocess
import shutil
import tempfile
import time
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('sedsnet_source', ROOT / 'cmake/sedsnet_source.py')
source = importlib.util.module_from_spec(spec)
spec.loader.exec_module(source)


class SourceSelectionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.remote = self.root / 'remote'
        source.git('init', '-b', 'main', self.remote)
        source.git('-C', self.remote, 'config', 'user.email', 'test@example.invalid')
        source.git('-C', self.remote, 'config', 'user.name', 'Test')
        for name in ('CMakeLists.txt', 'Cargo.toml', 'build.rs'):
            (self.remote / name).write_text('initial\n')
        self.commit()
        self.cache = self.root / 'cache'

    def commit(self):
        source.git('-C', self.remote, 'add', '.')
        source.git('-C', self.remote, '-c', 'commit.gpgsign=false', 'commit', '-m', 'fixture')

    def test_updates_main_without_destroying_prepared_old_source(self):
        first = source.select_source(self.cache, str(self.remote), [])
        (first / 'Cargo.toml').write_text('board preparation\n')
        (self.remote / 'build.rs').write_text('updated main\n')
        self.commit()
        second = source.select_source(self.cache, str(self.remote), [])
        self.assertNotEqual(first, second)
        self.assertEqual((second / 'build.rs').read_text(), 'updated main\n')
        self.assertEqual((first / 'Cargo.toml').read_text(), 'board preparation\n')
        self.assertEqual(source.select_source(self.cache, str(self.remote), []), second)

    def test_dev_updates_and_offline_fallback_preserve_prepared_source(self):
        source.git('-C', self.remote, 'checkout', '-b', 'dev')
        (self.remote / 'build.rs').write_text('arena dev initial\n')
        self.commit()
        first = source.select_source(self.cache, str(self.remote), [], ref='dev')
        (first / 'Cargo.toml').write_text('prepared board schema\n')
        (self.remote / 'build.rs').write_text('arena dev updated\n')
        self.commit()
        second = source.select_source(self.cache, str(self.remote), [], ref='dev')
        self.assertNotEqual(first, second)
        self.assertEqual((first / 'Cargo.toml').read_text(), 'prepared board schema\n')
        self.assertEqual((second / 'build.rs').read_text(), 'arena dev updated\n')
        self.assertEqual(source.select_source(self.cache, 'unavailable', [], offline=True, ref='dev'), second)
        with self.assertRaises(ValueError):
            source.select_source(self.cache, '', [], ref='dev;bad')

    def test_network_failure_uses_last_successful_source(self):
        first = source.select_source(self.cache, str(self.remote), [])
        self.assertEqual(source.select_source(self.cache, str(self.root / 'missing'), []), first)

    def test_offline_upgrade_uses_existing_checkout(self):
        self.assertEqual(source.select_source(self.cache, 'unavailable', [self.remote], offline=True), self.remote)
        self.assertEqual(source.select_source(self.cache, str(self.root / 'missing'), [self.remote]), self.remote)

    def test_cmake_reconfigure_retries_fetch_and_honors_override(self):
        project = self.root / 'project'
        (project / 'cmake').mkdir(parents=True)
        for name in ('sedsnet_source.cmake', 'sedsnet_source.py'):
            shutil.copyfile(ROOT / 'cmake' / name, project / 'cmake' / name)
        (project / 'cmake/prepare_sedsnet.cmake').write_text(
            'file(WRITE "${SEDSNET_SOURCE_DIR}/prepared" "yes")\n')
        (project / 'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.24)\nproject(source_test NONE)\ninclude(FetchContent)\ninclude(cmake/sedsnet_source.cmake)\nFetchContent_Declare(sedsnet GIT_REPOSITORY invalid GIT_TAG main)\nFetchContent_MakeAvailable(sedsnet)\nif(NOT EXISTS "${sedsnet_SOURCE_DIR}/prepared")\n message(FATAL_ERROR "Preparation missing")\nendif()\n')
        local = project / 'SEDSnet'
        local.mkdir()
        for name in ('CMakeLists.txt', 'Cargo.toml', 'build.rs'):
            (local / name).write_text('')
        def configure(*args):
            result = subprocess.run(['cmake', '-S', str(project), '-B', str(self.root / 'build'), *args],
                                    text=True, capture_output=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            return result.stderr
        self.assertIn('offline/local', configure('-DSEDSNET_OFFLINE=ON'))
        self.assertIn('main unavailable', configure('-DSEDSNET_OFFLINE=OFF',
                      f'-DSEDSNET_REPOSITORY={self.root / "missing"}'))
        self.assertNotIn('main unavailable', configure(f'-DFETCHCONTENT_SOURCE_DIR_SEDSNET={local}'))

        # Reproduce a deleted temporary override persisted in CMakeCache.txt.
        override = self.root / 'temporary-override'
        shutil.copytree(local, override)
        self.assertNotIn('main unavailable', configure(f'-DFETCHCONTENT_SOURCE_DIR_SEDSNET={override}'))
        shutil.rmtree(override)
        recovered = configure()
        self.assertIn('Ignoring missing or incomplete SEDSnet source override', recovered)
        self.assertIn('main unavailable', recovered)
        cache = (self.root / 'build/CMakeCache.txt').read_text()
        self.assertIn('FETCHCONTENT_SOURCE_DIR_SEDSNET:PATH=\n', cache)
        self.assertIn(f'SEDSNET_DIR:PATH={local}\n', cache)
        self.assertNotIn('Ignoring missing or incomplete', configure('-DSEDSNET_OFFLINE=ON'))

        incomplete = self.root / 'incomplete-override'
        incomplete.mkdir()
        self.assertIn('Ignoring missing or incomplete', configure(
            f'-DFETCHCONTENT_SOURCE_DIR_SEDSNET={incomplete}'))

    def test_offline_without_source_fails_clearly(self):
        with self.assertRaisesRegex(RuntimeError, 'No usable SEDSnet source'):
            source.select_source(self.cache, 'unavailable', [], offline=True)

    def test_broken_online_main_does_not_silently_select_stale_version(self):
        first = source.select_source(self.cache, str(self.remote), [])
        (self.remote / 'Cargo.toml').unlink()
        self.commit()
        with self.assertRaisesRegex(RuntimeError, 'not a usable'):
            source.select_source(self.cache, str(self.remote), [])
        self.assertEqual(source.select_source(self.cache, '', [], offline=True), first)


class CacheRecoveryTests(unittest.TestCase):
    """An interrupted fetch must not poison the build-local cache for later configures."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name).resolve()
        self.remote = self.root / 'remote'
        source.git('init', '-b', 'main', self.remote)
        for revision in ('one', 'two'):  # Two commits: a depth-1 fetch then negotiates shallow info.
            for name in ('CMakeLists.txt', 'Cargo.toml', 'build.rs'):
                (self.remote / name).write_text(revision + '\n')
            source.git('-C', self.remote, 'add', '.')
            source.git('-C', self.remote, '-c', 'user.name=Test', '-c', 'user.email=test@example.invalid',
                       '-c', 'commit.gpgsign=false', 'commit', '-m', revision)
        self.cache = self.root / 'build/_deps/sedsnet-main'
        self.upstream = self.cache / 'upstream.git'

    def old(self, path):
        stamp = source.PROCESS_START - 60
        os.utime(path, (stamp, stamp))
        return path

    def poison(self):
        """The state a killed first fetch leaves: an object-less bare repo holding shallow.lock."""
        self.cache.mkdir(parents=True)
        source.git('init', '--bare', self.upstream)
        lock = self.upstream / 'shallow.lock'
        lock.write_text('')
        return self.old(lock)

    def select(self, repository=None, **kwargs):
        kwargs.setdefault('backoff', 0)
        return source.select_source(self.cache, repository or str(self.remote), [], **kwargs)

    def test_poisoned_cache_fails_plain_fetch(self):
        lock = self.poison()
        with self.assertRaises(subprocess.CalledProcessError) as caught:
            source.git('--git-dir', self.upstream, 'fetch', '--depth=1', str(self.remote),
                       '+refs/heads/main:refs/heads/main')
        self.assertIn('shallow.lock', caught.exception.stderr)

    def test_empty_upstream_with_stale_shallow_lock_recovers(self):
        lock = self.poison()
        self.assertEqual(source.upstream_state(self.upstream), 'empty')
        selected = self.select()
        self.assertTrue(source.usable(selected))
        self.assertFalse(lock.exists())
        self.assertEqual(source.upstream_state(self.upstream), 'ok')

    def test_stale_lock_in_populated_cache_is_removed_but_objects_kept(self):
        first = self.select()
        lock = self.upstream / 'shallow.lock'
        lock.write_text('')
        self.old(lock)
        self.assertEqual(source.stale_locks(self.upstream, source.PROCESS_START), [lock])
        self.assertEqual(self.select(), first)
        self.assertFalse(lock.exists())
        self.assertEqual(source.git('-C', first, 'rev-parse', 'HEAD').stdout.strip(), first.name)

    def test_lock_newer_than_process_is_not_stale(self):
        self.select()
        lock = self.upstream / 'shallow.lock'
        lock.write_text('')
        future = time.time() + 60
        os.utime(lock, (future, future))
        self.assertEqual(source.stale_locks(self.upstream, source.PROCESS_START), [])
        source.repair_upstream(self.cache, self.upstream, source.PROCESS_START)
        self.assertTrue(lock.exists())

    def test_empty_or_invalid_upstream_directory_is_rebuilt(self):
        self.upstream.mkdir(parents=True)
        self.assertEqual(source.upstream_state(self.upstream), 'invalid')
        self.assertTrue(source.usable(self.select()))
        shutil.rmtree(self.upstream)
        self.upstream.write_text('not a repository\n')
        self.assertEqual(source.upstream_state(self.upstream), 'invalid')
        self.assertTrue(source.usable(self.select()))

    def test_timeout_then_success_clears_its_own_lock(self):
        # The remote stalls after negotiation once (like a dropped GitHub
        # transfer); the killed fetch leaves shallow.lock behind.
        marker = self.root / 'stalled-once'
        pid_file = self.root / 'stall.pid'
        hook = self.root / 'stall-hook'
        hook.write_text('#!/bin/sh\nif [ ! -e "%s" ]; then : > "%s"; echo $$ > "%s"; exec sleep 120; fi\n'
                        'exec "$@"\n' % (marker, marker, pid_file))
        hook.chmod(0o755)
        config = self.root / 'gitconfig'
        source.git('config', '--file', config, 'uploadpack.packObjectsHook', hook)
        with mock.patch.dict(os.environ, {'GIT_CONFIG_GLOBAL': str(config)}), \
                mock.patch.object(source, 'backoff_sleep') as sleep:
            selected = self.select(f'file://{self.remote}', timeout=2, backoff=3)
        self.assertTrue(source.usable(selected))
        sleep.assert_called_once_with(3)
        self.assertFalse((self.upstream / 'shallow.lock').exists())
        # The timed-out fetch's whole process tree was killed, not orphaned.
        pid = int(pid_file.read_text())
        with self.assertRaises(ProcessLookupError):
            for _ in range(50):
                os.kill(pid, 0)
                time.sleep(0.1)

    def test_transient_errors_retry_with_backoff(self):
        real_git = source.git
        failures = iter(['fatal: unable to access: Could not resolve host: github.com',
                         'fatal: early EOF'])

        def flaky(*args, **kwargs):
            if 'fetch' in args:
                message = next(failures, None)
                if message:
                    raise subprocess.CalledProcessError(128, ['git', *args], '', message)
            return real_git(*args, **kwargs)

        with mock.patch.object(source, 'git', side_effect=flaky), \
                mock.patch.object(source, 'backoff_sleep') as sleep:
            selected = self.select(backoff=2)
        self.assertTrue(source.usable(selected))
        self.assertEqual([call.args[0] for call in sleep.call_args_list], [2, 4])

    def test_permanent_error_falls_back_without_retrying(self):
        first = self.select()
        with mock.patch.object(source, 'backoff_sleep') as sleep:
            self.assertEqual(self.select(str(self.root / 'missing'), backoff=5), first)
        sleep.assert_not_called()

    def test_network_failure_uses_fetched_copy_without_marker(self):
        first = self.select()
        (self.cache / 'last-source.txt').unlink()
        self.assertEqual(self.select(str(self.root / 'missing')), first)

    def test_offline_with_valid_cache_ignores_broken_upstream(self):
        first = self.select()
        shutil.rmtree(self.upstream)
        self.upstream.mkdir()
        (self.upstream / 'shallow.lock').write_text('')
        self.assertEqual(self.select('unavailable', offline=True), first)
        # Offline mode never touches the cache.
        self.assertTrue((self.upstream / 'shallow.lock').exists())

    def test_offline_with_invalid_cache_explains_why(self):
        first = self.select()
        shutil.rmtree(first)
        shutil.rmtree(self.upstream)
        source.git('init', '--bare', self.upstream)
        (self.upstream / 'shallow.lock').write_text('')
        with self.assertRaises(RuntimeError) as caught:
            self.select('unavailable', offline=True)
        message = str(caught.exception)
        self.assertIn('No usable SEDSnet source', message)
        self.assertIn('offline mode', message)
        self.assertIn(f'last-source.txt names {first}', message)
        self.assertIn(f'{self.upstream} is empty', message)
        self.assertIn('lock from an interrupted fetch', message)
        self.assertIn('FETCHCONTENT_SOURCE_DIR_SEDSNET', message)

    def test_cleanup_only_touches_validated_cache_entries(self):
        self.cache.mkdir(parents=True)
        outside = self.root / 'upstream.git'
        outside.mkdir()
        for path, name in ((outside, 'upstream.git'), (self.cache / 'other', 'upstream.git'),
                           (self.cache, 'sedsnet-main')):
            with self.assertRaises(RuntimeError):
                source.owned(self.cache, path, name)
        link = self.cache / 'upstream.git'
        link.symlink_to(outside)
        with self.assertRaises(RuntimeError):
            source.owned(self.cache, link, 'upstream.git')
        self.assertEqual(source.upstream_state(link), 'invalid')
        with self.assertRaises(RuntimeError):
            source.repair_upstream(self.cache, link, source.PROCESS_START)
        self.assertTrue(outside.is_dir())
        with self.assertRaises(RuntimeError):
            source.owned(Path('/tmp'), Path('/tmp/upstream.git'), 'upstream.git')
        self.assertEqual(source.owned(self.cache, self.cache / 'x' / '..' / 'last-source.txt',
                                      'last-source.txt'), self.cache / 'last-source.txt')


if __name__ == '__main__':
    unittest.main()
