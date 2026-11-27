# RPi-Jukebox-RFID Version 3
# Copyright (c) See file LICENSE in project root folder
"""Setup of the Spotify Soloist service: API key, service control and update status

Soloist runs as the systemd user service ``soloist.service`` next to the Jukebox. Its unit
loads the Soloist API key from an environment file (``SOLOIST_API_KEY=...``, mode 600) and
passes it to Soloist, which only accepts the key as a command line argument.

The key is a secret: it is written here, but never read back, returned or logged. Callers
only learn whether a key is configured.

The updater (:mod:`soloist_updater`) records its results in a JSON status file, read by
:func:`read_update_status`::

    {
        "last_download": "2026-11-27T18:05:00+00:00",   # last successful download
        "next_update": "2026-12-27T18:05:00+00:00",     # when the next download is due
        "version": "soloist 1.4.0.23 build ...",         # output of soloist --version
        "build_time": "2026-11-27T18:01:43+00:00",       # parsed from version, if it parsed
        "expires": "2027-02-25T18:01:43+00:00",          # build_time + 90 days, if known
        "sha256": "...",                                 # of the installed executable
        "last_check": "2026-11-28T03:12:00+00:00",
        "error": null                                     # message of the last failure
    }
"""
import json
import logging
import os
import re
import subprocess
import tempfile

logger = logging.getLogger('jb.spotify.soloist')

ENV_VARIABLE = 'SOLOIST_API_KEY'
#: Characters a Soloist API key may contain. Restricting them also keeps the environment
#: file free of quotes, spaces and line breaks.
API_KEY_PATTERN = re.compile(r'^[A-Za-z0-9_\-]{8,512}$')
UPDATE_STATUS_FIELDS = ('last_download', 'next_update', 'version', 'build_time', 'expires', 'last_check', 'error')


def api_key_configured(filename: str) -> bool:
    """Return True if the environment file sets a non-empty API key."""
    try:
        with open(filename) as f:
            for line in f:
                name, _, value = line.strip().partition('=')
                if name == ENV_VARIABLE and value:
                    return True
    except OSError:
        pass
    return False


def write_api_key(filename: str, api_key: str) -> None:
    """Store the API key in the environment file (mode 600), or remove the file for an empty key.

    :raises ValueError: if the key contains characters a Soloist API key cannot contain
    """
    api_key = (api_key or '').strip()
    if not api_key:
        if os.path.exists(filename):
            os.remove(filename)
        logger.info("Soloist API key removed")
        return
    if not API_KEY_PATTERN.match(api_key):
        raise ValueError("This does not look like a Soloist API key "
                         "(expected letters, digits, '_' and '-', e.g. spak_...)")
    directory = os.path.dirname(os.path.abspath(filename))
    os.makedirs(directory, exist_ok=True)
    # Write to a private temporary file first, so the key is never readable by others
    fd, tmp = tempfile.mkstemp(dir=directory, prefix='.soloist.env.')
    try:
        with os.fdopen(fd, 'w') as f:
            f.write("# Spotify Soloist API key, loaded by soloist.service. Keep this file private.\n")
            f.write(f"{ENV_VARIABLE}={api_key}\n")
        os.chmod(tmp, 0o600)
        os.replace(tmp, filename)
    except BaseException:
        if os.path.exists(tmp):
            os.remove(tmp)
        raise
    logger.info("Soloist API key stored")


def read_update_status(filename: str) -> dict:
    """Return the updater status (see the module docs), or an empty dict if there is none."""
    try:
        with open(filename) as f:
            data = json.load(f)
    except FileNotFoundError:
        return {}
    except (OSError, ValueError) as e:
        logger.warning(f"Could not read the Soloist update status '{filename}': {e}")
        return {}
    if not isinstance(data, dict):
        return {}
    return {key: data.get(key) for key in UPDATE_STATUS_FIELDS if data.get(key) is not None}


def systemctl_user(*args: str, timeout: float = 20.0) -> None:
    """Run ``systemctl --user`` with ``args``.

    :raises RuntimeError: with systemctl's message if the command fails
    """
    try:
        result = subprocess.run(['systemctl', '--user', *args], capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired) as e:
        raise RuntimeError(f"systemctl --user {' '.join(args)} failed: {e}") from e
    if result.returncode != 0:
        message = (result.stderr or result.stdout).strip() or f"exit code {result.returncode}"
        raise RuntimeError(f"systemctl --user {' '.join(args)} failed: {message}")


def restart_service(unit: str) -> None:
    """Restart Soloist, e.g. to load a new API key."""
    systemctl_user('restart', unit)


def start_update(unit: str) -> None:
    """Start the updater in the background. It downloads a fresh build and restarts Soloist."""
    systemctl_user('start', '--no-block', unit)
