import os
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

import jukebox.cfghandler
import jukebox.plugs as plugs
import jukebox.publishing as publishing

from components.player import spotify_plugin
from components.player.backends.spotify import SpotifyBackend
from components.player.coordinator import PlayerCoordinator


@pytest.fixture
def config(monkeypatch, tmp_path):
    cfg = jukebox.cfghandler.ConfigHandler('jukebox-test')
    cfg.config_dict({'spotify': {
        'enable': True,
        'credentials_file': str(tmp_path / 'spotify.yaml'),
        'web_api': {'token_cache_file': str(tmp_path / 'spotify-token.json')},
    }})
    monkeypatch.setattr(spotify_plugin, 'cfg', cfg)
    monkeypatch.setattr(spotify_plugin, 'cfg_credentials', jukebox.cfghandler.ConfigHandler('spotify-test'))
    return cfg


@pytest.fixture
def registered(monkeypatch, config):
    monkeypatch.setattr(publishing, 'get_publisher', Mock(return_value=Mock()))
    monkeypatch.setattr(SpotifyBackend, 'start', Mock())
    monkeypatch.setattr(plugs, 'register', Mock())
    monkeypatch.setattr(plugs, 'loaded_as', Mock(return_value='player'))
    return plugs.register


def mpd_backend():
    return SimpleNamespace(stop=Mock(), exit=Mock(), set_active=Mock(), play_album=Mock())


def test_resolve_path_anchors_at_src_jukebox():
    resolved = spotify_plugin.resolve_path('../../shared/settings/spotify.yaml')
    repo_root = resolved[:resolved.index(os.path.join(os.sep, 'shared', 'settings'))]
    assert os.path.isdir(os.path.join(repo_root, 'src', 'jukebox'))
    assert spotify_plugin.resolve_path('/tmp/spotify.yaml') == '/tmp/spotify.yaml'


def test_disabled_spotify_registers_nothing(config):
    config.setn('spotify', 'enable', value=False)
    coordinator = PlayerCoordinator()

    assert spotify_plugin.register_spotify_backend(coordinator, 'components.player.plugin') is None
    assert coordinator.list_backends() == []


def test_enabled_spotify_registers_backend_and_account(registered):
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', mpd_backend())

    backend = spotify_plugin.register_spotify_backend(coordinator, 'components.player.plugin')

    assert coordinator.list_backends() == ['mpd', 'spotify']
    assert coordinator.get_default_backend() == 'mpd'
    assert coordinator.get_active_backend() == 'mpd'
    backend.start.assert_called_once_with()
    account, = registered.call_args.args
    assert isinstance(account, spotify_plugin.SpotifyAccount)
    assert registered.call_args.kwargs == {'name': 'spotify', 'package': 'player'}


def test_go_librespot_is_the_default_engine(config):
    engine = spotify_plugin.create_engine()

    assert engine.player_type() == 'go-librespot'
    assert engine.client.base_url == 'http://localhost:3678'


def test_soloist_engine_is_selectable(config):
    config.setn('spotify', 'engine', value='soloist')
    config.setn('spotify', 'soloist', value={'port': 9191})

    engine = spotify_plugin.create_engine()

    assert engine.player_type() == 'soloist'
    assert engine.client.url == 'ws://127.0.0.1:9191'


def test_unknown_engine_disables_backend(registered, config):
    config.setn('spotify', 'engine', value='nope')
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', mpd_backend())

    with pytest.raises(ValueError, match="Unknown Spotify engine 'nope'"):
        spotify_plugin.create_engine()
    assert spotify_plugin.register_spotify_backend(coordinator, 'components.player.plugin') is None
    assert coordinator.list_backends() == ['mpd']


def test_registration_errors_do_not_propagate(registered, monkeypatch):
    monkeypatch.setattr(spotify_plugin, 'create_web_api', Mock(side_effect=RuntimeError('broken')))
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', mpd_backend())

    assert spotify_plugin.register_spotify_backend(coordinator, 'components.player.plugin') is None
    assert coordinator.list_backends() == ['mpd']


def test_spotify_cards_switch_backends_through_coordinator(registered):
    mpd = mpd_backend()
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', mpd)
    backend = spotify_plugin.register_spotify_backend(coordinator, 'components.player.plugin')
    backend.engine.client = Mock()
    backend.engine.client.status.return_value = {'stopped': False, 'paused': False}

    coordinator.play_album('Artist', 'Album', 'spotify:album:AID', 'spotify')

    mpd.stop.assert_called_once_with()
    mpd.set_active.assert_called_with(False)
    backend.engine.client.load.assert_called_once_with('spotify:album:AID')
    assert coordinator.get_active_backend() == 'spotify'

    coordinator.stop()
    backend.engine.client.stop.assert_called_once_with()

    coordinator.play_album('Artist', 'Local Album')

    assert backend.engine.client.stop.call_count == 2
    mpd.play_album.assert_called_once_with('Artist', 'Local Album')
    assert coordinator.get_active_backend() == 'mpd'


def test_spotify_connect_playback_selects_backend(registered):
    mpd = mpd_backend()
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', mpd)
    backend = spotify_plugin.register_spotify_backend(coordinator, 'components.player.plugin')
    backend.engine.client = Mock()
    # Spotify Connect playback, which go-librespot reports without play_origin_device_id
    backend.engine.client.status.return_value = {'stopped': False, 'paused': False, 'play_origin_device_id': None}

    backend._status_poll()

    mpd.stop.assert_called_once_with()
    assert coordinator.get_active_backend() == 'spotify'


def test_client_id_round_trip(config):
    assert spotify_plugin.read_client_id() is None

    spotify_plugin.write_client_id('abc123')

    assert spotify_plugin.read_client_id() == 'abc123'


def test_account_set_client_id_rebuilds_web_api(registered, config):
    web_api = Mock(client_id='new', is_connected=Mock(return_value=False))
    account = spotify_plugin.SpotifyAccount(go_librespot_backend(), web_api)

    status = account.set_client_id(' new ')

    web_api.set_client_id.assert_called_once_with('new')
    assert spotify_plugin.read_client_id() == 'new'
    assert status == {
        'engine': 'go_librespot', 'engine_connected': True, 'paired': None, 'device_name': None,
        'client_id_configured': True, 'web_api_connected': False,
    }


def go_librespot_backend():
    return Mock(connected=True, session=Mock(return_value={'connected': True, 'paired': None, 'device_name': None}))


def soloist_account(config, tmp_path, paired=True):
    config.setn('spotify', 'soloist', value={
        'api_key_file': str(tmp_path / 'soloist.env'),
        'update_status_file': str(tmp_path / 'status.json'),
    })
    backend = Mock(connected=True, session=Mock(return_value={
        'connected': True, 'paired': paired, 'device_name': 'Phoniebox'}))
    web_api = Mock(client_id=None, is_connected=Mock(return_value=False))
    return spotify_plugin.SpotifyAccount(backend, web_api, engine='soloist')


def test_soloist_auth_status_reports_pairing_key_and_updates(registered, config, tmp_path):
    account = soloist_account(config, tmp_path, paired=False)
    (tmp_path / 'status.json').write_text('{"last_download": "2026-11-27T18:05:00+00:00", "error": null, "x": 1}')

    assert account.auth_status() == {
        'engine': 'soloist', 'engine_connected': True, 'paired': False, 'device_name': 'Phoniebox',
        'client_id_configured': False, 'web_api_connected': False,
        'api_key_configured': False,
        'update': {'last_download': '2026-11-27T18:05:00+00:00'},
    }


def test_set_soloist_api_key_restarts_soloist(registered, config, tmp_path, monkeypatch):
    restart = Mock()
    monkeypatch.setattr(spotify_plugin.soloist_service, 'restart_service', restart)
    account = soloist_account(config, tmp_path)

    result = account.set_soloist_api_key(' spak_abc123XYZ ')

    restart.assert_called_once_with('soloist.service')
    assert (result['restarted'], result['error']) == (True, None)
    assert result['status']['api_key_configured'] is True
    assert 'spak_abc123XYZ' not in repr(result)
    registered_publisher = spotify_plugin.publishing.get_publisher()
    registered_publisher.send.assert_called()


def test_set_soloist_api_key_keeps_key_when_restart_fails(registered, config, tmp_path, monkeypatch):
    monkeypatch.setattr(spotify_plugin.soloist_service, 'restart_service',
                        Mock(side_effect=RuntimeError('Unit soloist.service not found.')))
    account = soloist_account(config, tmp_path)

    result = account.set_soloist_api_key('spak_abc123XYZ')

    assert result['restarted'] is False
    assert 'not found' in result['error']
    assert result['status']['api_key_configured'] is True


def test_set_soloist_api_key_does_not_restart_for_go_librespot(registered, config, tmp_path, monkeypatch):
    restart = Mock()
    monkeypatch.setattr(spotify_plugin.soloist_service, 'restart_service', restart)
    config.setn('spotify', 'soloist', value={'api_key_file': str(tmp_path / 'soloist.env')})
    account = spotify_plugin.SpotifyAccount(go_librespot_backend(), Mock(client_id=None))

    assert account.set_soloist_api_key('spak_abc123XYZ')['restarted'] is False
    restart.assert_not_called()


def test_invalid_soloist_api_key_is_rejected(registered, config, tmp_path):
    account = soloist_account(config, tmp_path)

    with pytest.raises(ValueError, match='Soloist API key'):
        account.set_soloist_api_key('spak_abc\nEVIL=1')
    assert not (tmp_path / 'soloist.env').exists()


def test_update_soloist_starts_update_service(registered, config, tmp_path, monkeypatch):
    start = Mock()
    monkeypatch.setattr(spotify_plugin.soloist_service, 'start_update', start)
    account = soloist_account(config, tmp_path)

    assert account.update_soloist() == {'started': True, 'error': None}
    start.assert_called_once_with('soloist-update-now.service')

    start.side_effect = RuntimeError('no such unit')
    assert account.update_soloist() == {'started': False, 'error': 'no such unit'}


def test_session_changes_publish_auth_status(registered):
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', mpd_backend())
    backend = spotify_plugin.register_spotify_backend(coordinator, 'components.player.plugin')
    account, = registered.call_args.args

    assert backend.on_session_change == account._publish_auth_status


def test_play_spotify_cards_are_migrated(tmp_path):
    cards = tmp_path / 'cards.yaml'
    cards.write_text(
        "'A':\n  alias: play_spotify\n  args: spotify:track:T\n"
        "'B':\n  alias: play_spotify\n  args: ['https://open.spotify.com/album/AID']\n"
        "'C':\n  alias: play_card\n  args: [folder]\n"
        "'D':\n  alias: play_spotify\n"
    )

    assert spotify_plugin.migrate_play_spotify_cards(str(cards)) == ['A', 'B']

    migrated = jukebox.cfghandler.ConfigHandler('cards-test')
    jukebox.cfghandler.load_yaml(migrated, str(cards))
    assert migrated['A'] == {'alias': 'play_single', 'args': ['spotify:track:T', 'spotify']}
    assert migrated['B'] == {'alias': 'play_single', 'args': ['https://open.spotify.com/album/AID', 'spotify']}
    assert migrated['C'] == {'alias': 'play_card', 'args': ['folder']}
    # Without a URI there is nothing to play, so the card is left for the user to fix
    assert migrated['D'] == {'alias': 'play_spotify'}
    assert spotify_plugin.migrate_play_spotify_cards(str(cards)) == []
    assert spotify_plugin.migrate_play_spotify_cards(str(tmp_path / 'missing.yaml')) == []


def test_lookup_resolves_share_links_with_their_details():
    web_api = Mock()
    web_api.get_metadata.return_value = {
        'uri': 'spotify:playlist:37i9dQZF1DXcBWIGoYBM5M', 'type': 'playlist', 'name': "Today's Top Hits",
        'artists': ['Spotify'], 'album': None, 'cover_url': 'cover', 'duration_ms': None,
    }
    account = spotify_plugin.SpotifyAccount(Mock(), web_api)

    result = account.lookup('https://open.spotify.com/playlist/37i9dQZF1DXcBWIGoYBM5M?si=abc')

    web_api.get_metadata.assert_called_once_with('spotify:playlist:37i9dQZF1DXcBWIGoYBM5M')
    assert result == {
        'uri': 'spotify:playlist:37i9dQZF1DXcBWIGoYBM5M', 'type': 'playlist', 'name': "Today's Top Hits",
        'artists': ['Spotify'], 'album': None, 'cover_url': 'cover', 'duration_ms': None,
    }


def test_lookup_without_details_still_returns_the_content():
    web_api = Mock()
    web_api.get_metadata.return_value = {}
    account = spotify_plugin.SpotifyAccount(Mock(), web_api)

    # Audiobooks play as shows
    assert account.lookup('https://open.spotify.com/intl-de/audiobook/BOOK') == {
        'uri': 'spotify:show:BOOK', 'type': 'show', 'name': None,
        'artists': [], 'album': None, 'cover_url': None, 'duration_ms': None,
    }


def test_lookup_rejects_other_text():
    with pytest.raises(ValueError, match='Not a valid Spotify reference'):
        spotify_plugin.SpotifyAccount(Mock(), Mock()).lookup('https://example.com/playlist/X')
