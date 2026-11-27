"""Tests of the Soloist systemd units written by installation/components/setup_spotify.sh.

The script's functions are sourced with systemctl and sudo stubbed out, so nothing is installed.
"""
import shutil
import subprocess
from configparser import ConfigParser
from pathlib import Path

import pytest

REPO = Path(__file__).parents[2]
SCRIPT = REPO / 'installation' / 'components' / 'setup_spotify.sh'

HARNESS = r'''
set -u
source <(sed -e '/^main "\$@"$/d' -e "s|^SCRIPT_DIR=.*|SCRIPT_DIR=$1|" "$2")
SYSTEMD_USER_DIR="$3"
DEVICE_NAME="$4"
systemctl() { :; }
sudo() { :; }
validate_device_name
install_soloist_services
'''


def render(tmp_path, device_name='Phoniebox'):
    harness = tmp_path / 'harness.sh'
    harness.write_text(HARNESS)
    units = tmp_path / 'units'
    units.mkdir(exist_ok=True)
    result = subprocess.run(
        ['bash', str(harness), str(SCRIPT.parent), str(SCRIPT), str(units), device_name],
        capture_output=True, text=True, timeout=30)
    return result, units


def unit(units, name):
    parser = ConfigParser(interpolation=None, strict=False)
    parser.optionxform = str
    parser.read(units / name)
    return parser


@pytest.fixture(scope='module')
def units(tmp_path_factory):
    result, units = render(tmp_path_factory.mktemp('soloist'), 'Kids Room')
    assert result.returncode == 0, result.stderr
    return units


def test_all_units_are_written(units):
    assert sorted(p.name for p in units.iterdir()) == [
        'soloist-update-now.service', 'soloist-update.service', 'soloist-update.timer', 'soloist.service']


def test_soloist_listens_on_loopback_only_and_reads_the_key_from_its_file(units):
    service = unit(units, 'soloist.service')['Service']
    exec_start = service['ExecStart']
    assert '--ws 127.0.0.1:9090' in exec_start
    assert '--device-name "Kids Room"' in exec_start
    # The key is only referenced: systemd fills it in from the environment file
    assert '--api-key ${SOLOIST_API_KEY}' in exec_start
    assert service['EnvironmentFile'] == '-' + str(REPO / 'shared' / 'settings' / 'soloist.env')
    assert 'SOLOIST_API_KEY}" ]' in service['ExecCondition']


def test_expired_build_triggers_an_update_instead_of_a_restart(units):
    service = unit(units, 'soloist.service')['Service']
    assert service['Restart'] == 'on-failure'
    assert service['RestartPreventExitStatus'] == '10'
    assert '$$EXIT_STATUS" != 10' in service['ExecStopPost']
    assert 'start --no-block soloist-update-now.service' in service['ExecStopPost']


def test_updaters_run_the_update_tool(units):
    updater = REPO / 'src' / 'jukebox' / 'run_update_soloist.py'
    assert unit(units, 'soloist-update.service')['Service']['ExecStart'].endswith(f'{updater}')
    assert unit(units, 'soloist-update-now.service')['Service']['ExecStart'].endswith(f'{updater} --force')
    timer = unit(units, 'soloist-update.timer')['Timer']
    assert (timer['OnCalendar'], timer['Persistent']) == ('daily', 'true')


@pytest.mark.skipif(shutil.which('systemd-analyze') is None, reason='systemd-analyze not available')
def test_units_pass_systemd_analyze(units):
    result = subprocess.run(['systemd-analyze', 'verify', '--user', *sorted(str(p) for p in units.iterdir())],
                            capture_output=True, text=True, timeout=60)
    # The Soloist binary is not installed here; everything else must be clean
    problems = [line for line in (result.stdout + result.stderr).splitlines()
                if line.startswith('soloist') and 'is not executable' not in line]
    assert problems == []


@pytest.mark.parametrize('name', ['Bad"Name', '50% off', 'Price $5', "it's", ' leading', 'back\\slash', 'x' * 64])
def test_device_names_that_could_break_the_unit_are_rejected(tmp_path, name):
    result, units = render(tmp_path, name)
    assert result.returncode != 0
    assert 'Invalid device name' in result.stdout + result.stderr
    assert not list(units.iterdir())


@pytest.mark.parametrize('engine', ['nope', ''])
def test_unknown_engine_is_rejected(engine):
    result = subprocess.run(['bash', str(SCRIPT), '--engine', engine], capture_output=True, text=True, timeout=30)
    assert result.returncode != 0
    assert 'Unknown engine' in result.stdout + result.stderr
