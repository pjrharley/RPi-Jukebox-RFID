"""Optional Spotify backend registration for the player plugin.

When ``spotify.enable`` is set, the Spotify backend is registered with the player
coordinator as ``spotify``, playing through the engine selected by ``spotify.engine``.
Spotify account functions that are not part of the player contract (engine and Web API
setup, catalog search) are registered as the plugin ``player.spotify``.

## Publishes

* spotify.auth_status: on registration, on setup changes and whenever the engine
  connects, disconnects, or is paired with or unpaired from a Spotify account
"""

import logging
import os

import jukebox.cfghandler
import jukebox.plugs as plugs
import jukebox.publishing as publishing

from .backends.spotify import DEFAULT_SHUFFLE, SpotifyBackend, soloist_service, uri_utils
from .backends.spotify.engine import SpotifyEngine
from .backends.spotify.go_librespot_client import GoLibrespotClient
from .backends.spotify.go_librespot_engine import GoLibrespotEngine
from .backends.spotify.soloist_client import SoloistClient
from .backends.spotify.soloist_engine import SoloistEngine
from .backends.spotify.resume import ResumeStore
from .backends.spotify.web_api import SpotifyWebApi
from .content_settings import ContentSettingsStore
from .coordinator import PlayerCoordinator


logger = logging.getLogger('jb.spotify')
cfg = jukebox.cfghandler.get_handler('jukebox')
cfg_credentials = jukebox.cfghandler.get_handler('spotify')


def resolve_path(path: str) -> str:
    """Resolve a config path relative to ``src/jukebox``, like all other settings paths."""
    expanded = os.path.expanduser(path)
    if os.path.isabs(expanded):
        return expanded
    base = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..'))
    return os.path.abspath(os.path.join(base, expanded))


def credentials_file() -> str:
    return resolve_path(cfg.setndefault('spotify', 'credentials_file',
                                        value='../../shared/settings/spotify.yaml'))


def read_client_id():
    """Return the Spotify app client id from the credentials file, or None."""
    filename = credentials_file()
    if not os.path.isfile(filename):
        logger.info(f"No Spotify credentials file at '{filename}'")
        return None
    try:
        jukebox.cfghandler.load_yaml(cfg_credentials, filename)
    except Exception as e:
        logger.error(f"Could not read Spotify credentials file '{filename}': {e}")
        return None
    return cfg_credentials.getn('client_id', default=None) or None


def write_client_id(client_id: str) -> None:
    """Store the Spotify app client id in the credentials file."""
    filename = credentials_file()
    os.makedirs(os.path.dirname(filename), exist_ok=True)
    with cfg_credentials:
        cfg_credentials.setn('client_id', value=client_id)
        jukebox.cfghandler.write_yaml(cfg_credentials, filename)


def migrate_play_spotify_cards(filename: str) -> list:
    """Rewrite cards of the former ``play_spotify`` alias to provider-aware ``play_single`` cards.

    Earlier versions of the Spotify integration used a dedicated card alias. The backend
    plays any Spotify URI through ``play_single``, so the URI is kept as is.

    :param filename: Card database file
    :return: IDs of the migrated cards
    """
    if not os.path.isfile(filename):
        return []
    cfg_cards = jukebox.cfghandler.get_handler('cards')
    jukebox.cfghandler.load_yaml(cfg_cards, filename)
    migrated = []
    with cfg_cards:
        for card_id, card in cfg_cards.items():
            if not isinstance(card, dict) or card.get('alias') != 'play_spotify':
                continue
            args = card.get('args')
            uri = args[0] if isinstance(args, list) and args else args
            if not uri:
                logger.warning(f"Card '{card_id}' uses play_spotify without a Spotify URI and is left unchanged")
                continue
            card['alias'] = 'play_single'
            card['args'] = [uri, 'spotify']
            migrated.append(card_id)
        if migrated:
            jukebox.cfghandler.write_yaml(cfg_cards, filename)
    return migrated


def shuffle_defaults() -> dict:
    """Shuffle mode per Spotify URI type, from ``player.content_defaults.shuffle``.

    Configured types replace the built-in :data:`DEFAULT_SHUFFLE`; ``null`` leaves shuffle
    unchanged for that type.
    """
    configured = cfg.getn('player', 'content_defaults', 'shuffle', default=None)
    if configured is None:
        return dict(DEFAULT_SHUFFLE)
    if not isinstance(configured, dict):
        logger.warning("player.content_defaults.shuffle must map content types to true/false, using the defaults")
        return dict(DEFAULT_SHUFFLE)
    return {**DEFAULT_SHUFFLE, **{str(key): value for key, value in configured.items()}}


def create_web_api() -> SpotifyWebApi:
    redirect_port = cfg.setndefault('spotify', 'web_api', 'redirect_port', value=8080)
    cache_path = resolve_path(cfg.setndefault('spotify', 'web_api', 'token_cache_file',
                                              value='../../shared/settings/spotify-token.json'))
    return SpotifyWebApi(client_id=read_client_id(), redirect_port=redirect_port, cache_path=cache_path)


def engine_name() -> str:
    return cfg.getn('spotify', 'engine', default='go_librespot')


def soloist_api_key_file() -> str:
    return resolve_path(cfg.setndefault('spotify', 'soloist', 'api_key_file',
                                        value='../../shared/settings/soloist.env'))


def soloist_install_dir() -> str:
    return resolve_path(cfg.setndefault('spotify', 'soloist', 'install_dir', value='~/.local/lib/soloist'))


def soloist_update_status_file() -> str:
    return resolve_path(cfg.setndefault('spotify', 'soloist', 'update_status_file',
                                        value='~/.local/lib/soloist/status.json'))


def soloist_service_unit() -> str:
    return cfg.setndefault('spotify', 'soloist', 'service', value='soloist.service')


def soloist_update_unit() -> str:
    return cfg.setndefault('spotify', 'soloist', 'update_now_service', value='soloist-update-now.service')


class SpotifyAccount:
    """Spotify account functions beside the player contract (``player.spotify``)."""

    def __init__(self, backend: SpotifyBackend, web_api: SpotifyWebApi, engine: str = 'go_librespot'):
        self.backend = backend
        self.web_api = web_api
        self.engine = engine

    def _publish_auth_status(self):
        publishing.get_publisher().send('spotify.auth_status', self.auth_status())

    @plugs.tag
    def auth_status(self) -> dict:
        """Return the playback engine and Web API setup state.

        * ``engine``: ``soloist`` or ``go_librespot``
        * ``engine_connected``: the Jukebox reaches the engine
        * ``paired``: the engine is signed in to a Spotify account (None if the engine cannot tell)
        * ``device_name``: Spotify Connect name of the box, if the engine reports it
        * ``client_id_configured``, ``web_api_connected``: Web API setup
        * Soloist only: ``api_key_configured`` and ``update`` (see :mod:`soloist_service`)

        Secrets such as the Soloist API key are never part of the result.
        """
        session = self.backend.session()
        status = {
            'engine': self.engine,
            'engine_connected': self.backend.connected,
            'paired': session.get('paired'),
            'device_name': session.get('device_name'),
            'client_id_configured': bool(self.web_api.client_id),
            'web_api_connected': self.web_api.is_connected(),
        }
        if self.engine == 'soloist':
            status['api_key_configured'] = soloist_service.api_key_configured(soloist_api_key_file())
            status['update'] = soloist_service.read_update_status(soloist_update_status_file())
        return status

    @plugs.tag
    def set_soloist_api_key(self, api_key: str) -> dict:
        """Store the Soloist API key (empty to remove it) and restart Soloist to use it.

        :return: ``{'status': auth_status, 'restarted': bool, 'error': message or None}``.
            The key is saved even if Soloist cannot be restarted.
        :raises ValueError: if the key cannot be a Soloist API key
        """
        soloist_service.write_api_key(soloist_api_key_file(), api_key)
        restarted, error = False, None
        if self.engine == 'soloist':
            try:
                soloist_service.restart_service(soloist_service_unit())
                restarted = True
            except RuntimeError as e:
                logger.error(f"Could not restart Soloist with the new API key: {e}")
                error = str(e)
        self._publish_auth_status()
        return {'status': self.auth_status(), 'restarted': restarted, 'error': error}

    @plugs.tag
    def update_soloist(self) -> dict:
        """Download a fresh Soloist build now and restart Soloist with it.

        Runs in the background; progress appears in ``auth_status()['update']``.

        :return: ``{'started': bool, 'error': message or None}``
        """
        try:
            soloist_service.start_update(soloist_update_unit())
        except RuntimeError as e:
            logger.error(f"Could not start the Soloist update: {e}")
            return {'started': False, 'error': str(e)}
        return {'started': True, 'error': None}

    @plugs.tag
    def set_client_id(self, client_id: str) -> dict:
        """Store the Spotify app client id and rebuild the Web API client"""
        client_id = (client_id or '').strip()
        write_client_id(client_id)
        self.web_api.set_client_id(client_id)
        self._publish_auth_status()
        return self.auth_status()

    @plugs.tag
    def start_auth(self) -> dict:
        """Start the Web API authorization (PKCE) and return the URL to open"""
        return self.web_api.start_auth()

    @plugs.tag
    def complete_auth(self, code_or_url: str) -> dict:
        """Complete the Web API authorization with the redirect URL or code"""
        result = self.web_api.complete_auth(code_or_url)
        self._publish_auth_status()
        return result

    @plugs.tag
    def search(self, query: str, types: str = 'track,album,playlist', limit: int = 10) -> list:
        """Search the Spotify catalog"""
        return self.web_api.search(query, types, limit)

    @plugs.tag
    def lookup(self, link: str) -> dict:
        """Look up a Spotify share link or URI, to assign it to a card.

        Also finds what search does not return, such as Spotify's own playlists. Name, owner
        and cover come from the Web API where Spotify provides them: without them, the
        content can still be assigned and played.

        :param link: An ``open.spotify.com`` share link or a ``spotify:`` URI
        :return: The content in the shape of a search result
        :raises ValueError: if ``link`` is not a Spotify link or URI
        """
        uri = uri_utils.normalize_uri(link)
        metadata = self.web_api.get_metadata(uri)
        return {
            'uri': uri,
            'type': uri_utils.parse_uri(uri)[0],
            'name': metadata.get('name'),
            'artists': metadata.get('artists') or [],
            'album': metadata.get('album'),
            'cover_url': metadata.get('cover_url'),
            'duration_ms': metadata.get('duration_ms'),
        }


def register_spotify_backend(player_ctrl: PlayerCoordinator, plugin_module_name: str):
    """Register the Spotify backend with the coordinator if it is enabled in the config.

    Errors are logged and never propagate, so a broken Spotify setup cannot keep
    the default (MPD) backend from loading.

    :return: The registered backend, or None if Spotify is disabled or failed to load
    """
    if not cfg.setndefault('spotify', 'enable', value=False):
        return None
    try:
        return _register_spotify_backend(player_ctrl, plugin_module_name)
    except Exception as e:
        logger.error(f"Spotify backend disabled: {e.__class__.__name__}: {e}")
        return None


def create_go_librespot_engine() -> GoLibrespotEngine:
    return GoLibrespotEngine(GoLibrespotClient(
        host=cfg.setndefault('spotify', 'go_librespot', 'host', value='localhost'),
        port=cfg.setndefault('spotify', 'go_librespot', 'port', value=3678),
    ))


def create_soloist_engine() -> SoloistEngine:
    return SoloistEngine(SoloistClient(
        host=cfg.setndefault('spotify', 'soloist', 'host', value='127.0.0.1'),
        port=cfg.setndefault('spotify', 'soloist', 'port', value=9090),
    ))


#: Playback engines selectable with ``spotify.engine``
ENGINES = {
    'go_librespot': create_go_librespot_engine,
    'soloist': create_soloist_engine,
}


def create_engine() -> SpotifyEngine:
    """Create the playback engine selected by ``spotify.engine`` (default: go-librespot)."""
    name = engine_name()
    if name not in ENGINES:
        raise ValueError(f"Unknown Spotify engine '{name}', expected one of: {', '.join(ENGINES)}")
    return ENGINES[name]()


def _register_spotify_backend(player_ctrl: PlayerCoordinator, plugin_module_name: str) -> SpotifyBackend:
    engine = create_engine()
    web_api = create_web_api()
    resume_file = resolve_path(cfg.setndefault('spotify', 'resume_file',
                                               value='../../shared/settings/spotify_resume.json'))
    content_settings_file = resolve_path(cfg.setndefault('player', 'content_settings_file',
                                                         value='../../shared/settings/content_settings.yaml'))
    backend = SpotifyBackend(engine, web_api,
                             poll_interval=cfg.setndefault('spotify', 'status_poll_interval', value=0.25),
                             resume_store=ResumeStore(resume_file),
                             content_settings=ContentSettingsStore(content_settings_file),
                             shuffle_defaults=shuffle_defaults(),
                             # The box's second-swipe action, configured with the local player
                             second_swipe_action=cfg.getn('playermpd', 'second_swipe_action', 'alias',
                                                          default='none'))
    backend.on_external_playback = lambda: player_ctrl.select_backend('spotify')
    player_ctrl.register_backend('spotify', backend)
    backend.start()

    account = SpotifyAccount(backend, web_api, engine=engine_name())
    plugs.register(account, name='spotify', package=plugs.loaded_as(plugin_module_name))
    backend.on_session_change = account._publish_auth_status
    account._publish_auth_status()
    logger.info(f"Registered Spotify player backend ({engine.player_type()})")
    return backend
