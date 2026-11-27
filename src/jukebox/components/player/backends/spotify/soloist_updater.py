# RPi-Jukebox-RFID Version 3
# Copyright (c) See file LICENSE in project root folder
"""Download, install and refresh the Spotify Soloist binary

Spotify does not allow redistributing Soloist, so the box downloads it from Spotify's
servers itself. Builds expire 90 days after their build date (an expired build exits with
code 10), and Spotify publishes no version information, so the box simply downloads a
fresh build every 30 days (:data:`UPDATE_INTERVAL`):

* ``soloist-update.timer`` runs the updater daily; it does nothing until an update is due
* ``soloist-update-now.service`` forces an update: from the Web App, the setup script, or
  when Soloist exits with code 10

An update downloads into a staging directory, checks the archive (only the ``soloist``
executable, for the right CPU, and ``--version`` must run), keeps the previous build as
``soloist.prev`` and restarts Soloist once nothing is playing. If the new build does not
bring up its WebSocket API, the previous build is restored.

The build time parsed from ``--version`` is extra information only (the output format is
not documented): if it parses, it is shown in the Web App and an update is due earlier
when it reveals fewer than :data:`EXPIRY_MARGIN` days left.

Spotify publishes no signatures or checksums (https://github.com/spotify/soloist/issues/31),
so the download is protected by HTTPS from Spotify's host only. The SHA-256 of every
installed build is recorded in the status file.
"""
import contextlib
import datetime
import fcntl
import hashlib
import json
import logging
import os
import platform
import re
import shutil
import struct
import subprocess
import tarfile
import tempfile
import time

import requests

logger = logging.getLogger('jb.spotify.soloist.update')

DOWNLOAD_BASE = 'https://soloist-builds.spotifycdn.com'
#: Archive per platform, see https://developer.spotify.com/documentation/soloist/reference/downloads-and-updates
ARCHIVES = {
    'arm64': 'soloist_release_arm64.tar.gz',
    'arm32': 'soloist_release_arm32.tar.gz',
    'x86_64': 'soloist_release_x86_64.tar.gz',
}
#: ELF machine type of each platform's executable
ELF_MACHINES = {'arm64': 0xB7, 'arm32': 0x28, 'x86_64': 0x3E}
EXECUTABLE = 'soloist'
UPDATE_INTERVAL = datetime.timedelta(days=30)
BUILD_LIFETIME = datetime.timedelta(days=90)
EXPIRY_MARGIN = datetime.timedelta(days=14)
EXIT_EXPIRED = 10
MAX_DOWNLOAD_BYTES = 256 * 1024 * 1024
#: Seconds the new build gets to bring up its WebSocket API before it is rolled back
TRIAL_SECONDS = 60


class UpdateError(Exception):
    """Raised when a build cannot be downloaded, checked or installed."""
    pass


class UnsupportedPlatform(UpdateError):
    pass


def soloist_platform(machine: str = None, bits: int = None) -> str:
    """Return the Soloist platform (``arm64``, ``arm32``, ``x86_64``) of this system.

    The bitness of the running Python decides between ARM builds, because Raspberry Pi OS can
    run a 64-bit kernel (``aarch64``) with a 32-bit userland.

    :raises UnsupportedPlatform: e.g. on ARMv6 (Pi Zero W, Pi 1), which Soloist does not support
    """
    machine = (machine or platform.machine()).lower()
    bits = bits or struct.calcsize('P') * 8
    if machine in ('x86_64', 'amd64') and bits == 64:
        return 'x86_64'
    if machine in ('aarch64', 'arm64'):
        return 'arm64' if bits == 64 else 'arm32'
    if machine.startswith('armv7') or machine.startswith('armv8'):
        return 'arm32'
    raise UnsupportedPlatform(f"Spotify Soloist has no build for this system ({machine}, {bits}-bit). "
                              "Use the go-librespot engine instead.")


def archive_url(soloist_platform_name: str) -> str:
    return f'{DOWNLOAD_BASE}/{ARCHIVES[soloist_platform_name]}'


def parse_build_time(version: str):
    """Return the build time from ``soloist --version`` output, or None if it does not parse.

    Soloist 1.4 prints e.g. ``soloist 1.4.0.23 build 1795802503 (20261127) (...) (linux/arm)``,
    where the number after ``build`` is the Unix build time.
    """
    match = re.search(r'\bbuild (\d{9,11})\b', version or '')
    if not match:
        return None
    build_time = datetime.datetime.fromtimestamp(int(match.group(1)), datetime.timezone.utc)
    # Reject numbers that cannot be a build time, should the format change
    if not datetime.datetime(2025, 1, 1, tzinfo=datetime.timezone.utc) <= build_time <= utcnow() + \
            datetime.timedelta(days=2):
        return None
    return build_time


def utcnow() -> datetime.datetime:
    return datetime.datetime.now(datetime.timezone.utc)


def _parse_time(value):
    try:
        parsed = datetime.datetime.fromisoformat(value)
    except (TypeError, ValueError):
        return None
    return parsed if parsed.tzinfo else parsed.replace(tzinfo=datetime.timezone.utc)


def update_reason(status: dict, now: datetime.datetime, binary_exists: bool, expired: bool = False):
    """Return why an update is due, or None if it is not."""
    if not binary_exists:
        return 'Soloist is not installed'
    if expired:
        return 'the installed build has expired'
    last_download = _parse_time(status.get('last_download'))
    if last_download is None:
        return 'no download is recorded'
    if now >= last_download + UPDATE_INTERVAL:
        return f'the last download is older than {UPDATE_INTERVAL.days} days'
    expires = _parse_time(status.get('expires'))
    if expires is not None and now >= expires - EXPIRY_MARGIN:
        # Spotify may still serve the same build, so try at most once a day
        last_check = _parse_time(status.get('last_check'))
        if last_check is None or now >= last_check + datetime.timedelta(hours=20):
            return f'the build expires on {expires:%Y-%m-%d}'
    return None


def sha256(filename: str) -> str:
    digest = hashlib.sha256()
    with open(filename, 'rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def download(url: str, target: str, timeout: float = 60.0) -> None:
    """Download ``url`` (HTTPS only) to ``target``."""
    if not url.startswith('https://'):
        raise UpdateError(f"Refusing to download Soloist over an insecure connection: {url}")
    try:
        with requests.get(url, stream=True, timeout=timeout) as response:
            response.raise_for_status()
            size = 0
            with open(target, 'wb') as f:
                for chunk in response.iter_content(chunk_size=1024 * 1024):
                    size += len(chunk)
                    if size > MAX_DOWNLOAD_BYTES:
                        raise UpdateError(f"Download of {url} exceeds {MAX_DOWNLOAD_BYTES // 1024 // 1024} MB")
                    f.write(chunk)
    except requests.RequestException as e:
        raise UpdateError(f"Download of {url} failed: {e}") from e


def extract_executable(archive: str, directory: str) -> str:
    """Extract only the ``soloist`` executable from the archive and return its path.

    Members are never extracted by their own path, so the archive cannot write elsewhere.
    """
    try:
        with tarfile.open(archive, 'r:gz') as tar:
            members = [m for m in tar.getmembers() if os.path.basename(m.name) == EXECUTABLE and m.isfile()]
            if len(members) != 1:
                raise UpdateError(f"Expected one '{EXECUTABLE}' executable in the archive, found {len(members)}")
            source = tar.extractfile(members[0])
            target = os.path.join(directory, EXECUTABLE)
            with source, open(target, 'wb') as f:
                shutil.copyfileobj(source, f)
    except (tarfile.TarError, OSError, EOFError) as e:
        raise UpdateError(f"Could not extract the Soloist archive: {e}") from e
    os.chmod(target, 0o755)
    return target


def check_elf(filename: str, soloist_platform_name: str) -> None:
    """Make sure the file is an executable for this platform's CPU."""
    with open(filename, 'rb') as f:
        header = f.read(20)
    if len(header) < 20 or header[:4] != b'\x7fELF':
        raise UpdateError("The downloaded file is not a Linux executable")
    byteorder = 'little' if header[5] == 1 else 'big'
    machine = int.from_bytes(header[18:20], byteorder)
    expected = ELF_MACHINES[soloist_platform_name]
    if machine != expected:
        raise UpdateError(f"The downloaded executable is for another CPU (ELF machine {machine:#x}, "
                          f"expected {expected:#x} for {soloist_platform_name})")


def read_version(executable: str) -> str:
    """Run ``soloist --version`` and return its output."""
    try:
        result = subprocess.run([executable, '--version'], capture_output=True, text=True, timeout=30)
    except (OSError, subprocess.TimeoutExpired) as e:
        raise UpdateError(f"The downloaded Soloist does not run: {e}") from e
    if result.returncode == EXIT_EXPIRED:
        raise UpdateError("Spotify still serves an expired Soloist build")
    if result.returncode != 0:
        output = (result.stderr or result.stdout).strip()[:200]
        raise UpdateError(f"'soloist --version' failed with exit code {result.returncode}: {output}")
    return result.stdout.strip()


def systemctl(*args: str, timeout: float = 60.0) -> subprocess.CompletedProcess:
    return subprocess.run(['systemctl', '--user', *args], capture_output=True, text=True, timeout=timeout)


class SoloistUpdater:
    """Keeps the Soloist binary in ``install_dir`` fresh.

    :param install_dir: Directory holding ``soloist``, ``soloist.prev`` and the update lock
    :param status_file: JSON status file read by the Web App (see :mod:`soloist_service`)
    :param service: systemd user unit running Soloist
    :param is_idle: Callable returning True while Soloist plays nothing
    :param is_running: Callable returning True once Soloist's WebSocket API answers
    """

    def __init__(self, install_dir: str, status_file: str, service: str = 'soloist.service',
                 is_idle=None, is_running=None, soloist_platform_name: str = None):
        self.install_dir = install_dir
        self.status_file = status_file
        self.service = service
        self.is_idle = is_idle or (lambda: True)
        self.is_running = is_running or (lambda: True)
        self.platform = soloist_platform_name
        self.executable = os.path.join(install_dir, EXECUTABLE)
        self.previous = os.path.join(install_dir, EXECUTABLE + '.prev')

    # -- status -------------------------------------------------------------
    def read_status(self) -> dict:
        try:
            with open(self.status_file) as f:
                status = json.load(f)
            return status if isinstance(status, dict) else {}
        except (OSError, ValueError):
            return {}

    def write_status(self, status: dict) -> None:
        directory = os.path.dirname(os.path.abspath(self.status_file))
        os.makedirs(directory, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=directory, prefix='.status.')
        with os.fdopen(fd, 'w') as f:
            json.dump(status, f, indent=2)
        os.chmod(tmp, 0o644)
        os.replace(tmp, self.status_file)

    # -- service ------------------------------------------------------------
    def service_expired(self) -> bool:
        """True if Soloist last exited because its build expired."""
        try:
            result = systemctl('show', self.service, '--property', 'ExecMainStatus', '--value')
        except (OSError, subprocess.TimeoutExpired):
            return False
        return result.stdout.strip() == str(EXIT_EXPIRED)

    def service_enabled(self) -> bool:
        try:
            return systemctl('is-enabled', self.service).returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            return False

    def restart_service(self) -> None:
        result = systemctl('restart', self.service)
        if result.returncode != 0:
            raise UpdateError(f"Could not restart {self.service}: {(result.stderr or result.stdout).strip()}")

    def wait_until_idle(self, timeout: float, interval: float = 30.0) -> bool:
        for attempt in range(max(1, int(timeout // interval)) + 1):
            if self.is_idle():
                return True
            if attempt == 0:
                logger.info("Soloist is playing, waiting to restart it with the new build")
            time.sleep(interval)
        return False

    def wait_until_running(self, timeout: float = TRIAL_SECONDS, interval: float = 2.0) -> bool:
        for _ in range(max(1, int(timeout // interval))):
            if self.is_running():
                return True
            time.sleep(interval)
        return False

    # -- update -------------------------------------------------------------
    @contextlib.contextmanager
    def _lock(self):
        os.makedirs(self.install_dir, exist_ok=True)
        with open(os.path.join(self.install_dir, 'update.lock'), 'w') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                yield False
                return
            yield True

    def run(self, force: bool = False, wait_for_idle: float = 2 * 3600, restart: bool = True) -> bool:
        """Update Soloist if due (or ``force``).

        :param wait_for_idle: Seconds to wait for playback to end before restarting anyway
        :param restart: Restart the Soloist service with the new build if it is enabled
        :return: False if an update failed, True otherwise
        """
        with self._lock() as locked:
            if not locked:
                logger.info("Another Soloist update is running")
                return True
            return self._run(force, wait_for_idle, restart)

    def _run(self, force, wait_for_idle, restart) -> bool:
        status = self.read_status()
        now = utcnow()
        expired = self.service_expired()
        reason = 'an update was requested' if force else update_reason(
            status, now, os.path.isfile(self.executable), expired)
        if reason is None:
            logger.info(f"Soloist is up to date, next update on {status.get('next_update', 'unknown')}")
            return True
        logger.info(f"Updating Soloist: {reason}")
        status['last_check'] = now.isoformat(timespec='seconds')
        try:
            self._update(status, now, urgent=force or expired, restart=restart, wait_for_idle=wait_for_idle)
        except UpdateError as e:
            logger.error(f"Soloist update failed: {e}")
            status['error'] = str(e)
            self.write_status(status)
            return False
        status['error'] = None
        self.write_status(status)
        return True

    def _update(self, status: dict, now, urgent: bool, restart: bool, wait_for_idle: float) -> None:
        name = self.platform or soloist_platform()
        os.makedirs(self.install_dir, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=self.install_dir, prefix='.staging.') as staging:
            archive = os.path.join(staging, 'soloist.tar.gz')
            download(archive_url(name), archive)
            candidate = extract_executable(archive, staging)
            check_elf(candidate, name)
            version = read_version(candidate)
            digest = sha256(candidate)

            build_time = parse_build_time(version)
            # A failed update keeps the old dates, so the daily timer tries again tomorrow
            downloaded = {
                'last_download': now.isoformat(timespec='seconds'),
                'next_update': (now + UPDATE_INTERVAL).isoformat(timespec='seconds'),
            }
            if os.path.isfile(self.executable) and sha256(self.executable) == digest:
                logger.info(f"Spotify still serves the installed build ({version})")
                status.update(downloaded)
                return
            had_previous = os.path.isfile(self.executable)
            if had_previous:
                os.replace(self.executable, self.previous)
            shutil.move(candidate, self.executable)
        logger.info(f"Installed {version} (sha256 {digest})")

        if restart and self.service_enabled():
            self._restart_with_trial(urgent, wait_for_idle, had_previous)
        # Only a build that runs is recorded, a rolled back one leaves the previous details
        status.update(downloaded)
        status.update({
            'version': version,
            'sha256': digest,
            'build_time': build_time.isoformat(timespec='seconds') if build_time else None,
            'expires': (build_time + BUILD_LIFETIME).isoformat(timespec='seconds') if build_time else None,
        })

    def _restart_with_trial(self, urgent: bool, wait_for_idle: float, had_previous: bool) -> None:
        if not urgent and not self.wait_until_idle(wait_for_idle):
            logger.info("Soloist kept playing, restarting it anyway")
        self.restart_service()
        if self.wait_until_running():
            return
        if not had_previous:
            raise UpdateError("The new Soloist build does not start")
        logger.error("The new Soloist build does not start, restoring the previous build")
        os.replace(self.previous, self.executable)
        self.restart_service()
        raise UpdateError("The new Soloist build does not start, the previous build was restored")
