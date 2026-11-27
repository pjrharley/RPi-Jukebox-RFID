import os
import stat
import subprocess
from unittest.mock import Mock

import pytest

from components.player.backends.spotify import soloist_service


def test_api_key_is_written_privately(tmp_path):
    env = tmp_path / 'settings' / 'soloist.env'

    soloist_service.write_api_key(str(env), ' spak_abc-123_XYZ ')

    assert stat.S_IMODE(os.stat(env).st_mode) == 0o600
    assert 'SOLOIST_API_KEY=spak_abc-123_XYZ\n' in env.read_text()
    assert soloist_service.api_key_configured(str(env))
    # No temporary files are left behind
    assert os.listdir(env.parent) == ['soloist.env']


def test_api_key_is_replaced_and_removed(tmp_path):
    env = tmp_path / 'soloist.env'
    soloist_service.write_api_key(str(env), 'spak_first111')
    soloist_service.write_api_key(str(env), 'spak_second22')
    assert env.read_text().count('SOLOIST_API_KEY=') == 1
    assert 'spak_second22' in env.read_text()

    soloist_service.write_api_key(str(env), '')

    assert not env.exists()
    assert not soloist_service.api_key_configured(str(env))
    # Removing a key that is not there is fine
    soloist_service.write_api_key(str(env), '  ')


@pytest.mark.parametrize('key', ['spak_abc\nOTHER=1', 'spak "quoted"', 'spak_abc def', 'short', 'spak_$(reboot)'])
def test_keys_that_could_break_the_env_file_are_rejected(tmp_path, key):
    env = tmp_path / 'soloist.env'
    with pytest.raises(ValueError, match='Soloist API key'):
        soloist_service.write_api_key(str(env), key)
    assert not env.exists()


@pytest.mark.parametrize(('content', 'configured'), [
    ('# comment\nSOLOIST_API_KEY=spak_x\n', True),
    ('SOLOIST_API_KEY=\n', False),
    ('OTHER=1\n', False),
])
def test_api_key_configured(tmp_path, content, configured):
    env = tmp_path / 'soloist.env'
    env.write_text(content)
    assert soloist_service.api_key_configured(str(env)) is configured


def test_missing_api_key_file_is_not_configured(tmp_path):
    assert not soloist_service.api_key_configured(str(tmp_path / 'missing.env'))


def test_update_status_keeps_known_fields(tmp_path):
    status = tmp_path / 'status.json'
    status.write_text('{"last_download": "2026-11-27T18:05:00+00:00", "next_update": "2026-12-27T18:05:00+00:00",'
                      ' "version": "soloist 1.4.0.23", "error": null, "unexpected": true}')

    assert soloist_service.read_update_status(str(status)) == {
        'last_download': '2026-11-27T18:05:00+00:00',
        'next_update': '2026-12-27T18:05:00+00:00',
        'version': 'soloist 1.4.0.23',
    }


@pytest.mark.parametrize('content', [None, 'not json', '[1, 2]'])
def test_unreadable_update_status_is_empty(tmp_path, content):
    status = tmp_path / 'status.json'
    if content is not None:
        status.write_text(content)
    assert soloist_service.read_update_status(str(status)) == {}


def test_service_control_uses_user_units(monkeypatch):
    run = Mock(return_value=subprocess.CompletedProcess([], 0, '', ''))
    monkeypatch.setattr(soloist_service.subprocess, 'run', run)

    soloist_service.restart_service('soloist.service')
    soloist_service.start_update('soloist-update-now.service')

    assert [c.args[0] for c in run.call_args_list] == [
        ['systemctl', '--user', 'restart', 'soloist.service'],
        ['systemctl', '--user', 'start', '--no-block', 'soloist-update-now.service'],
    ]


def test_service_control_reports_systemctl_errors(monkeypatch):
    monkeypatch.setattr(soloist_service.subprocess, 'run', Mock(return_value=subprocess.CompletedProcess(
        [], 5, '', 'Failed to restart soloist.service: Unit soloist.service not found.\n')))
    with pytest.raises(RuntimeError, match='Unit soloist.service not found'):
        soloist_service.restart_service('soloist.service')

    monkeypatch.setattr(soloist_service.subprocess, 'run', Mock(side_effect=FileNotFoundError('systemctl')))
    with pytest.raises(RuntimeError, match='systemctl'):
        soloist_service.restart_service('soloist.service')
