#!/usr/bin/env python
"""
Download or refresh the Spotify Soloist binary used by the Spotify backend.

Spotify Soloist builds expire 90 days after their build date, so the box downloads a fresh
build from Spotify every 30 days. The systemd user units installed by
``installation/components/setup_spotify.sh --engine soloist`` run this tool:

* ``soloist-update.timer`` daily, without options: updates only when due
* ``soloist-update-now.service`` with ``--force``: from the Web App's "Update now" button,
  and when Soloist exits because its build expired

Paths come from the ``spotify.soloist`` section of the Jukebox configuration.
See :mod:`components.player.backends.spotify.soloist_updater` for the details.
"""
import argparse
import logging
import os
import sys

import jukebox.cfghandler
import jukebox.plugs
jukebox.plugs.ALLOW_DIRECT_IMPORTS = True
import components.player.spotify_plugin as spotify_plugin  # noqa: E402
from components.player.backends.spotify import soloist_updater  # noqa: E402
from components.player.backends.spotify.soloist_client import SoloistClient  # noqa: E402

logger = logging.getLogger()
logger.setLevel(logging.INFO)
logconsole = logging.StreamHandler()
logconsole.setFormatter(logging.Formatter('%(name)s - %(levelname)-8s: %(message)s'))
logger.addHandler(logconsole)

cfg = jukebox.cfghandler.get_handler('jukebox')


def soloist_state(timeout: float = 5.0):
    """Return Soloist's cached state, or None if its WebSocket API does not answer."""
    client = SoloistClient(host=cfg.getn('spotify', 'soloist', 'host', default='127.0.0.1'),
                           port=cfg.getn('spotify', 'soloist', 'port', default=9090), timeout=timeout)
    client.start()
    try:
        if not client.wait_for(lambda state: 'logged_in' in state, timeout):
            return None
        return client.snapshot()
    finally:
        client.close()


def is_idle() -> bool:
    state = soloist_state()
    return not (state and state.get('is_active') and state.get('status') in ('playing', 'buffering'))


def is_running() -> bool:
    return soloist_state() is not None


def main() -> int:
    script_path = os.path.abspath(os.path.dirname(os.path.realpath(__file__)))
    cfg_file_default = os.path.abspath(os.path.join(script_path, '../../shared/settings/jukebox.yaml'))

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('-c', '--conffile', metavar='FILE', default=cfg_file_default,
                        help=f"Jukebox configuration file [default: '{cfg_file_default}']")
    parser.add_argument('--force', action='store_true', help='Download a fresh build even if no update is due')
    parser.add_argument('--no-restart', action='store_true', help='Do not restart the Soloist service')
    parser.add_argument('--wait-for-idle', type=float, default=2 * 3600, metavar='SECONDS',
                        help='Wait this long for playback to end before restarting Soloist [default: 7200]')
    parser.add_argument('--check-platform', action='store_true',
                        help='Only print the Soloist build for this system, exit 2 if there is none')
    parser.add_argument('-v', '--verbose', action='store_true', help='Debug output')
    args = parser.parse_args()
    if args.verbose:
        logger.setLevel(logging.DEBUG)

    if args.check_platform:
        try:
            print(soloist_updater.soloist_platform())
        except soloist_updater.UnsupportedPlatform as e:
            print(e, file=sys.stderr)
            return 2
        return 0

    if os.path.isfile(args.conffile):
        jukebox.cfghandler.load_yaml(cfg, args.conffile)
    else:
        logger.warning(f"No Jukebox configuration at '{args.conffile}', using the defaults")
        cfg.config_dict({})
    updater = soloist_updater.SoloistUpdater(
        install_dir=spotify_plugin.soloist_install_dir(),
        status_file=spotify_plugin.soloist_update_status_file(),
        service=spotify_plugin.soloist_service_unit(),
        is_idle=is_idle,
        is_running=is_running,
    )
    ok = updater.run(force=args.force, wait_for_idle=args.wait_for_idle, restart=not args.no_restart)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
