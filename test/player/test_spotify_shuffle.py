"""Tests of the shuffle mode Spotify content starts with: content settings and type defaults."""
from unittest.mock import Mock, call

import pytest

import jukebox.publishing as publishing

from components.player.backends.spotify import DEFAULT_SHUFFLE, SpotifyBackend
from components.player.backends.spotify.engine import EngineState
from components.player.backends.spotify.go_librespot_engine import GoLibrespotEngine
from components.player.backends.spotify.resume import ResumeStore
from components.player.content_settings import ContentSettingsStore
from components.player.coordinator import PlayerCoordinator

ALBUM = 'spotify:album:A'
PLAYLIST = 'spotify:playlist:P'
LIKED = 'spotify:user:me:collection'
TRACK = 'spotify:track:T'
SHOW = 'spotify:show:S'
EPISODE = 'spotify:episode:E'


@pytest.fixture(autouse=True)
def publisher(monkeypatch):
    monkeypatch.setattr(publishing, 'get_publisher', Mock(return_value=Mock()))


def make_backend(shuffle_defaults=None, store=None):
    engine = Mock()
    engine.status.return_value = None
    return SpotifyBackend(engine, content_settings=store or ContentSettingsStore(),
                          shuffle_defaults=shuffle_defaults)


def loaded_shuffle(backend):
    return backend.engine.load.call_args.kwargs['shuffle']


@pytest.mark.parametrize(('uri', 'expected'), [
    (ALBUM, False),
    (PLAYLIST, True),
    ('spotify:artist:R', True),
    (LIKED, True),
    # Single tracks have nothing to shuffle: the mode stays as it is
    (TRACK, None),
    # Podcasts, audiobooks and episodes resume, so they never shuffle
    (SHOW, False),
    (EPISODE, False),
])
def test_content_starts_with_the_default_for_its_type(uri, expected):
    backend = make_backend()

    backend.play_single(uri)

    assert loaded_shuffle(backend) is expected


def test_content_setting_wins_over_the_default():
    backend = make_backend()
    backend.set_content_settings(ALBUM, shuffle=True)
    backend.set_content_settings(PLAYLIST, shuffle=False)

    backend.play_album('Band', 'Album', ALBUM)
    assert loaded_shuffle(backend) is True
    backend.play_album('Owner', 'Mix', PLAYLIST)
    assert loaded_shuffle(backend) is False


def test_share_links_use_the_setting_of_their_uri():
    backend = make_backend()
    backend.set_content_settings('https://open.spotify.com/album/A?si=x', shuffle=True)

    backend.play_album('Band', 'Album', ALBUM)

    assert loaded_shuffle(backend) is True


def test_configured_defaults_apply_and_null_leaves_shuffle_unchanged():
    backend = make_backend({'album': True, 'playlist': None})

    backend.play_single(ALBUM)
    assert loaded_shuffle(backend) is True
    backend.play_single(PLAYLIST)
    assert loaded_shuffle(backend) is None


def test_get_content_settings_reports_setting_default_and_support():
    backend = make_backend()

    assert backend.get_content_settings(ALBUM) == {
        'shuffle': None, 'defaults': {'shuffle': False}, 'supported': ['shuffle']}
    assert backend.set_content_settings(ALBUM, shuffle=True) == {
        'shuffle': True, 'defaults': {'shuffle': False}, 'supported': ['shuffle']}
    assert backend.set_content_settings(ALBUM, shuffle=None)['shuffle'] is None
    assert backend.get_content_settings(TRACK) == {
        'shuffle': None, 'defaults': {'shuffle': None}, 'supported': []}


@pytest.mark.parametrize('uri', [TRACK, SHOW, EPISODE])
def test_content_without_shuffle_rejects_the_setting(uri):
    with pytest.raises(ValueError, match='no shuffle setting'):
        make_backend().set_content_settings(uri, shuffle=True)


def test_settings_survive_a_restart(tmp_path):
    path = str(tmp_path / 'content_settings.yaml')
    make_backend(store=ContentSettingsStore(path)).set_content_settings(ALBUM, shuffle=True)

    backend = make_backend(store=ContentSettingsStore(path))
    backend.play_single(ALBUM)

    assert loaded_shuffle(backend) is True


def test_shuffle_button_does_not_change_the_content_setting():
    backend = make_backend()
    backend.play_album('Band', 'Album', ALBUM)
    backend.engine.status.return_value = None

    backend.shuffle('enable')

    backend.engine.set_shuffle.assert_called_once_with(True)
    assert backend.get_content_settings(ALBUM)['shuffle'] is None
    backend.play_album('Band', 'Album', ALBUM)
    assert loaded_shuffle(backend) is False


def test_built_in_defaults_match_the_default_configuration():
    import os
    from ruamel.yaml import YAML
    path = os.path.join(os.path.dirname(__file__), '../../resources/default-settings/jukebox.default.yaml')
    with open(path) as f:
        configured = YAML(typ='safe').load(f)['player']['content_defaults']['shuffle']

    assert configured == DEFAULT_SHUFFLE


# -- engines ---------------------------------------------------------------
def test_go_librespot_sets_shuffle_after_loading():
    client = Mock()
    GoLibrespotEngine(client).load(PLAYLIST, shuffle=True)

    assert client.method_calls == [call.load(PLAYLIST), call.set_shuffle(True)]


def test_go_librespot_leaves_shuffle_alone_without_a_mode():
    client = Mock()
    GoLibrespotEngine(client).load(TRACK)

    assert client.method_calls == [call.load(TRACK)]


def test_go_librespot_resume_sets_shuffle_before_seeking():
    client = Mock()
    GoLibrespotEngine(client).load(SHOW, position_ms=1000, skip_to_uri=EPISODE, shuffle=False)

    assert client.method_calls == [
        call.load(SHOW, play=False, skip_to_uri=EPISODE),
        call.set_shuffle(False),
        call.seek(1000),
        call.resume(),
    ]


def test_resumed_show_is_loaded_unshuffled():
    store = ResumeStore()
    store.update(SHOW, EPISODE, 61000, 600000)
    engine = Mock()
    engine.status.return_value = None
    backend = SpotifyBackend(engine, resume_store=store)

    backend.play_album('Author', 'Book', SHOW)

    engine.load.assert_called_once_with(SHOW, position_ms=61000, skip_to_uri=EPISODE, shuffle=False)


# -- coordinator -----------------------------------------------------------
def test_coordinator_routes_content_settings_to_the_provider():
    coordinator = PlayerCoordinator()
    mpd = Mock(spec=['play', 'stop'])
    coordinator.register_backend('mpd', mpd)
    coordinator.register_backend('spotify', make_backend())

    assert coordinator.set_content_settings(ALBUM, provider='spotify', shuffle=True)['shuffle'] is True
    assert coordinator.get_content_settings(ALBUM, provider='spotify')['shuffle'] is True
    # Reading settings does not switch the active backend
    assert coordinator.get_active_backend() == 'mpd'
    # Backends without content settings say so
    with pytest.raises(NotImplementedError, match='get_content_settings'):
        coordinator.get_content_settings('folder')


# -- configuration ---------------------------------------------------------
@pytest.mark.parametrize(('configured', 'expected'), [
    (None, DEFAULT_SHUFFLE),
    ({'album': True}, {**DEFAULT_SHUFFLE, 'album': True}),
    ({'playlist': None}, {**DEFAULT_SHUFFLE, 'playlist': None}),
    ('yes', DEFAULT_SHUFFLE),
])
def test_shuffle_defaults_come_from_the_configuration(monkeypatch, configured, expected):
    import jukebox.cfghandler
    import components.player.spotify_plugin as spotify_plugin
    cfg = jukebox.cfghandler.ConfigHandler('jukebox-shuffle-test')
    cfg.config_dict({} if configured is None else {'player': {'content_defaults': {'shuffle': configured}}})
    monkeypatch.setattr(spotify_plugin, 'cfg', cfg)

    assert spotify_plugin.shuffle_defaults() == expected


# -- second swipe ----------------------------------------------------------
def second_swipe_backend(state, action='toggle'):
    from components.player.backends.spotify.engine import EngineState, TrackInfo
    engine = Mock()
    backend = SpotifyBackend(engine, content_settings=ContentSettingsStore(), second_swipe_action=action)
    backend.play_album('Band', 'Album', 'https://open.spotify.com/album/A?si=x')
    engine.status.return_value = state and EngineState(state=state, context_uri=ALBUM,
                                                       track=TrackInfo(uri='spotify:track:T1'))
    return backend


@pytest.mark.parametrize(('state', 'expected'), [('pause', True), ('play', True), ('stop', False), (None, False)])
def test_second_swipe_needs_the_content_still_loaded(state, expected):
    assert second_swipe_backend(state).is_second_swipe_of(ALBUM) is expected


def test_second_swipe_needs_the_same_content():
    backend = second_swipe_backend('pause')

    assert backend.is_second_swipe_of(PLAYLIST) is False
    # Spotify Connect playback of other content replaced it
    import dataclasses
    backend.engine.status.return_value = dataclasses.replace(backend.engine.status.return_value, context_uri=PLAYLIST)
    assert backend.is_second_swipe_of(ALBUM) is False


def test_second_swipe_of_a_single_track_checks_the_track():
    from components.player.backends.spotify.engine import EngineState, TrackInfo
    engine = Mock()
    backend = SpotifyBackend(engine, content_settings=ContentSettingsStore(), second_swipe_action='toggle')
    backend.play_single(TRACK)
    engine.status.return_value = EngineState(state='pause', context_uri=ALBUM, track=TrackInfo(uri=TRACK))

    assert backend.is_second_swipe_of(TRACK) is True


def test_second_swipe_of_liked_songs_reported_as_a_playlist():
    engine = Mock()
    engine.status.return_value = EngineState(state='pause', context_uri='spotify:playlist:LIKED')
    backend = SpotifyBackend(engine, content_settings=ContentSettingsStore(), second_swipe_action='toggle')
    backend.play_album('Me', 'Liked Songs', content_uri=LIKED)

    assert backend.is_second_swipe_of(LIKED) is True

    # Something else was started from the Spotify app
    engine.status.return_value = EngineState(state='play', context_uri=PLAYLIST)
    assert backend.is_second_swipe_of(LIKED) is False


def test_second_swipe_runs_the_configured_action():
    backend = second_swipe_backend('pause')

    backend.play_second_swipe()

    backend.engine.toggle.assert_called_once_with()


@pytest.mark.parametrize('action', ['none', 'custom', None])
def test_without_a_second_swipe_action_cards_start_over(action):
    assert second_swipe_backend('pause', action).is_second_swipe_of(ALBUM) is False
