"""Tests of the Soloist updater with local archives and a fake systemctl. Nothing is downloaded."""
import datetime
import io
import json
import os
import subprocess
import tarfile
from unittest.mock import Mock

import pytest

from components.player.backends.spotify import soloist_updater
from components.player.backends.spotify.soloist_updater import SoloistUpdater, UpdateError

UTC = datetime.timezone.utc
NOW = datetime.datetime(2026, 11, 27, 18, 0, tzinfo=UTC)
VERSION = 'soloist 1.4.0.23 build 1795802503 (20261127) (gcedbef4d51) (linux/x86_64)'


def elf(machine=0x3E, payload=b'new build'):
    """A file with an ELF header for ``machine`` (little endian)."""
    header = b'\x7fELF' + bytes([2, 1, 1]) + bytes(11) + machine.to_bytes(2, 'little')
    return header + payload


def archive(members):
    """A tar.gz with ``members``: {name: bytes} for files, {name: None} for a symlink."""
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode='w:gz') as tar:
        for name, data in members.items():
            info = tarfile.TarInfo(name)
            if data is None:
                info.type = tarfile.SYMTYPE
                info.linkname = '/etc/passwd'
                tar.addfile(info)
            else:
                info.size = len(data)
                tar.addfile(info, io.BytesIO(data))
    return buffer.getvalue()


class FakeSystemd:
    def __init__(self, enabled=True, exit_status='0'):
        self.enabled = enabled
        self.exit_status = exit_status
        self.calls = []

    def __call__(self, *args, timeout=60.0):
        self.calls.append(args)
        if args[0] == 'show':
            return subprocess.CompletedProcess(args, 0, f'{self.exit_status}\n', '')
        if args[0] == 'is-enabled':
            return subprocess.CompletedProcess(args, 0 if self.enabled else 1, '', '')
        return subprocess.CompletedProcess(args, 0, '', '')

    @property
    def restarts(self):
        return [call for call in self.calls if call[0] == 'restart']


@pytest.fixture
def env(tmp_path, monkeypatch):
    """Updater environment: served archive, fake systemd and clock."""
    state = Mock()
    state.archive = archive({'soloist': elf()})
    state.downloads = []
    state.versions = [VERSION]

    def fake_download(url, target, timeout=60.0):
        state.downloads.append(url)
        if isinstance(state.archive, Exception):
            raise state.archive
        with open(target, 'wb') as f:
            f.write(state.archive)

    def fake_read_version(executable):
        assert os.access(executable, os.X_OK)
        return state.versions[0]

    state.systemd = FakeSystemd()
    monkeypatch.setattr(soloist_updater, 'download', fake_download)
    monkeypatch.setattr(soloist_updater, 'read_version', fake_read_version)
    monkeypatch.setattr(soloist_updater, 'systemctl', state.systemd)
    monkeypatch.setattr(soloist_updater, 'utcnow', lambda: NOW)
    monkeypatch.setattr(soloist_updater.time, 'sleep', Mock())
    state.install_dir = tmp_path / 'lib'
    state.status_file = tmp_path / 'lib' / 'status.json'

    def updater(**kwargs):
        return SoloistUpdater(str(state.install_dir), str(state.status_file), soloist_platform_name='x86_64', **kwargs)
    state.updater = updater
    return state


def install(env, content=b'old build', status=None):
    env.install_dir.mkdir(exist_ok=True)
    (env.install_dir / 'soloist').write_bytes(elf(payload=content))
    if status is not None:
        env.status_file.write_text(json.dumps(status))


def status(env):
    return json.loads(env.status_file.read_text())


# -- platform -----------------------------------------------------------------
@pytest.mark.parametrize(('machine', 'bits', 'expected'), [
    ('aarch64', 64, 'arm64'),
    # Raspberry Pi OS with a 64-bit kernel and a 32-bit userland
    ('aarch64', 32, 'arm32'),
    ('armv7l', 32, 'arm32'),
    ('x86_64', 64, 'x86_64'),
])
def test_platform(machine, bits, expected):
    assert soloist_updater.soloist_platform(machine, bits) == expected


@pytest.mark.parametrize(('machine', 'bits'), [('armv6l', 32), ('x86_64', 32), ('riscv64', 64)])
def test_unsupported_platform(machine, bits):
    with pytest.raises(soloist_updater.UnsupportedPlatform, match='go-librespot'):
        soloist_updater.soloist_platform(machine, bits)


def test_archive_urls():
    assert soloist_updater.archive_url('arm32') == 'https://soloist-builds.spotifycdn.com/soloist_release_arm32.tar.gz'


# -- version and due dates ----------------------------------------------------
def test_build_time_is_parsed_when_possible():
    assert soloist_updater.parse_build_time(VERSION) == datetime.datetime(2026, 11, 27, 18, 1, 43, tzinfo=UTC)
    assert soloist_updater.parse_build_time('soloist 2.0 (some new format)') is None
    assert soloist_updater.parse_build_time('soloist 1.4 build 0000000001') is None
    assert soloist_updater.parse_build_time(None) is None


@pytest.mark.parametrize(('state', 'exists', 'expired', 'due'), [
    ({}, False, False, True),
    ({}, True, False, True),
    ({'last_download': '2026-11-01T00:00:00+00:00'}, True, False, False),
    ({'last_download': '2026-10-27T00:00:00+00:00'}, True, False, True),
    ({'last_download': '2026-11-01T00:00:00+00:00'}, True, True, True),
    # The parsed build time shows the build expires within two weeks: try once a day
    ({'last_download': '2026-11-20T00:00:00+00:00', 'expires': '2026-12-05T00:00:00+00:00'}, True, False, True),
    ({'last_download': '2026-11-20T00:00:00+00:00', 'expires': '2026-12-05T00:00:00+00:00',
      'last_check': '2026-11-27T12:00:00+00:00'}, True, False, False),
    ({'last_download': '2026-11-20T00:00:00+00:00', 'expires': '2027-02-01T00:00:00+00:00'}, True, False, False),
    ({'last_download': 'garbage'}, True, False, True),
])
def test_update_reason(state, exists, expired, due):
    assert (soloist_updater.update_reason(state, NOW, exists, expired) is not None) is due


# -- archive checks -----------------------------------------------------------
def test_only_the_executable_is_extracted(tmp_path):
    path = tmp_path / 'a.tar.gz'
    path.write_bytes(archive({'soloist_release/README': b'x', '../../soloist': elf()}))
    target = soloist_updater.extract_executable(str(path), str(tmp_path))
    assert target == str(tmp_path / 'soloist')
    assert open(target, 'rb').read() == elf()
    assert not (tmp_path / 'README').exists()


@pytest.mark.parametrize('members', [
    {'README': b'x'},
    {'a/soloist': elf(), 'b/soloist': elf()},
    {'soloist': None},
])
def test_unexpected_archives_are_rejected(tmp_path, members):
    path = tmp_path / 'a.tar.gz'
    path.write_bytes(archive(members))
    with pytest.raises(UpdateError, match="one 'soloist'"):
        soloist_updater.extract_executable(str(path), str(tmp_path))


def test_corrupt_archive_is_rejected(tmp_path):
    path = tmp_path / 'a.tar.gz'
    path.write_bytes(b'not an archive')
    with pytest.raises(UpdateError, match='extract'):
        soloist_updater.extract_executable(str(path), str(tmp_path))


def test_executable_must_match_the_cpu(tmp_path):
    path = tmp_path / 'soloist'
    path.write_bytes(elf(machine=0xB7))
    soloist_updater.check_elf(str(path), 'arm64')
    with pytest.raises(UpdateError, match='another CPU'):
        soloist_updater.check_elf(str(path), 'arm32')
    path.write_bytes(b'#!/bin/sh\necho hi\n')
    with pytest.raises(UpdateError, match='not a Linux executable'):
        soloist_updater.check_elf(str(path), 'arm64')


def test_insecure_download_is_refused(tmp_path):
    with pytest.raises(UpdateError, match='insecure'):
        soloist_updater.download('http://soloist-builds.spotifycdn.com/x.tar.gz', str(tmp_path / 'x'))


@pytest.mark.parametrize(('returncode', 'match'), [(10, 'expired'), (1, 'exit code 1')])
def test_version_failures(monkeypatch, returncode, match):
    monkeypatch.setattr(soloist_updater.subprocess, 'run',
                        Mock(return_value=subprocess.CompletedProcess([], returncode, '', 'boom')))
    with pytest.raises(UpdateError, match=match):
        soloist_updater.read_version('/x/soloist')


# -- update flow --------------------------------------------------------------
def test_first_install_records_the_build(env):
    env.systemd.enabled = False

    assert env.updater().run()

    assert (env.install_dir / 'soloist').read_bytes() == elf()
    assert os.access(env.install_dir / 'soloist', os.X_OK)
    assert env.systemd.restarts == []
    recorded = status(env)
    assert recorded['last_download'] == '2026-11-27T18:00:00+00:00'
    assert recorded['next_update'] == '2026-12-27T18:00:00+00:00'
    assert recorded['version'] == VERSION
    assert recorded['build_time'] == '2026-11-27T18:01:43+00:00'
    assert recorded['expires'] == '2027-02-25T18:01:43+00:00'
    assert len(recorded['sha256']) == 64
    assert recorded['error'] is None
    # The staging directory is cleaned up
    assert sorted(os.listdir(env.install_dir)) == ['soloist', 'status.json', 'update.lock']


def test_up_to_date_build_is_not_downloaded(env):
    install(env, status={'last_download': '2026-11-20T00:00:00+00:00', 'next_update': '2026-12-20T00:00:00+00:00'})

    assert env.updater().run()

    assert env.downloads == []


def test_new_build_replaces_the_old_one_and_restarts_soloist(env):
    install(env, status={'last_download': '2026-10-01T00:00:00+00:00'})
    is_idle = Mock(side_effect=[False, True])

    assert env.updater(is_idle=is_idle).run()

    assert (env.install_dir / 'soloist').read_bytes() == elf()
    assert (env.install_dir / 'soloist.prev').read_bytes() == elf(payload=b'old build')
    # Waited for playback to end before restarting
    assert is_idle.call_count == 2
    assert env.systemd.restarts == [('restart', 'soloist.service')]
    assert status(env)['last_download'] == '2026-11-27T18:00:00+00:00'


def test_same_build_is_kept(env):
    install(env, content=b'new build', status={'last_download': '2026-10-01T00:00:00+00:00', 'version': 'old'})

    assert env.updater().run()

    assert not (env.install_dir / 'soloist.prev').exists()
    assert env.systemd.restarts == []
    assert status(env)['next_update'] == '2026-12-27T18:00:00+00:00'


def test_forced_update_restarts_without_waiting(env):
    install(env, status={'last_download': '2026-11-20T00:00:00+00:00'})
    is_idle = Mock(return_value=False)

    assert env.updater(is_idle=is_idle).run(force=True)

    is_idle.assert_not_called()
    assert env.systemd.restarts == [('restart', 'soloist.service')]


def test_expired_build_is_replaced_at_once(env):
    install(env, status={'last_download': '2026-11-20T00:00:00+00:00'})
    env.systemd.exit_status = '10'
    is_idle = Mock(return_value=False)

    assert env.updater(is_idle=is_idle).run()

    assert env.downloads
    is_idle.assert_not_called()


def test_build_that_does_not_start_is_rolled_back(env):
    old = {'last_download': '2026-10-01T00:00:00+00:00', 'version': 'soloist 1.3', 'next_update': '2026-10-31'}
    install(env, status=old)
    is_running = Mock(return_value=False)

    assert not env.updater(is_running=is_running).run()

    assert (env.install_dir / 'soloist').read_bytes() == elf(payload=b'old build')
    assert env.systemd.restarts == [('restart', 'soloist.service')] * 2
    recorded = status(env)
    assert 'previous build was restored' in recorded['error']
    # The failed build is not recorded, so the timer tries again tomorrow
    assert (recorded['version'], recorded['last_download']) == (old['version'], old['last_download'])


def test_failed_download_keeps_soloist_and_reports_the_error(env):
    install(env, status={'last_download': '2026-10-01T00:00:00+00:00'})
    env.archive = UpdateError('Download of https://... failed: 503 Server Error')

    assert not env.updater().run()

    assert (env.install_dir / 'soloist').read_bytes() == elf(payload=b'old build')
    recorded = status(env)
    assert '503' in recorded['error']
    assert recorded['last_check'] == '2026-11-27T18:00:00+00:00'
    assert recorded['last_download'] == '2026-10-01T00:00:00+00:00'


def test_wrong_cpu_build_is_not_installed(env):
    install(env, status={'last_download': '2026-10-01T00:00:00+00:00'})
    env.archive = archive({'soloist': elf(machine=0xB7)})

    assert not env.updater().run()

    assert (env.install_dir / 'soloist').read_bytes() == elf(payload=b'old build')
    assert 'another CPU' in status(env)['error']


def test_successful_update_clears_the_last_error(env):
    install(env, status={'last_download': '2026-10-01T00:00:00+00:00', 'error': 'old problem'})

    assert env.updater().run()

    assert status(env)['error'] is None


def test_concurrent_update_is_skipped(env):
    import fcntl
    env.install_dir.mkdir()
    with open(env.install_dir / 'update.lock', 'w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)

        assert env.updater().run(force=True)

    assert env.downloads == []


def test_restart_happens_after_waiting_too_long_for_playback_to_end(env):
    install(env, status={'last_download': '2026-10-01T00:00:00+00:00'})
    is_idle = Mock(return_value=False)

    assert env.updater(is_idle=is_idle).run(wait_for_idle=60)

    assert is_idle.call_count == 3
    assert env.systemd.restarts == [('restart', 'soloist.service')]
