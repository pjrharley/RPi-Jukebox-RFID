from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, sentinel

import pytest

import jukebox.publishing as publishing

import components.player.backends.mpd as mpd_module
from components.player.backends.mpd import PlayerMPD


def mpd_backend():
    return PlayerMPD.__new__(PlayerMPD)


def test_library_source_describes_local_views():
    source = mpd_backend().library_source()

    assert source == {
        'id': 'mpd',
        'label': 'Local',
        'views': [
            {
                'id': 'albums',
                'label': 'Albums',
                'kind': 'items',
                'content_types': ['album'],
            },
            {
                'id': 'folders',
                'label': 'Folders',
                'kind': 'folders',
                'content_types': [],
            },
        ],
    }


def test_album_catalog_adds_provider_metadata():
    backend = mpd_backend()
    backend.mpd_lock = nullcontext()
    backend.mpd_client = SimpleNamespace(list=sentinel.list)
    backend.mpd_retry_with_mutex = Mock(return_value=[
        {'albumartist': 'Reader', 'album': 'Stories'},
    ])

    assert backend.list_library_items(['album']) == [{
        'albumartist': 'Reader',
        'album': 'Stories',
        'provider': 'mpd',
        'content_uri': None,
        'cover_url': None,
        'content_type': 'album',
    }]
    assert backend.list_library_items(['playlist']) == []


def test_inactive_backend_does_not_publish_status(monkeypatch):
    publisher = Mock()
    monkeypatch.setattr(publishing, 'get_publisher', Mock(return_value=publisher))
    backend = mpd_backend()
    backend.mpd_status = {}
    backend.mpd_client = SimpleNamespace(
        status=sentinel.status,
        currentsong=sentinel.current_song,
    )
    backend.mpd_retry_with_mutex = Mock(side_effect=[
        {'state': 'stop'},
        {},
        {'state': 'stop'},
        {},
    ])
    backend.current_folder_status = {}
    backend.music_player_status = {'player_status': {}}
    backend._active = False

    backend._mpd_status_poll()

    publisher.send.assert_not_called()

    backend.set_active(True)
    publisher.reset_mock()
    backend._mpd_status_poll()

    publisher.send.assert_called_once_with(
        'playerstatus',
        {'state': 'stop', 'provider': 'mpd'},
    )


def test_seek_relative_sends_signed_offset():
    backend = mpd_backend()
    backend.mpd_lock = nullcontext()
    backend.mpd_client = Mock()

    backend.seek_relative(-10)
    backend.seek_relative('5')

    assert [c.args for c in backend.mpd_client.seekcur.call_args_list] == [('-10.0',), ('+5.0',)]


def loaded_player(state='pause', action=True):
    player = mpd_backend()
    player.mpd_lock = MagicMock()
    player.mpd_client = Mock()
    player.mpd_retry_with_mutex = Mock()
    player.second_swipe_action = Mock() if action else None
    player.last_played_content = None
    player.mpd_status = {'state': state}
    return player


def test_second_swipe_of_the_album_still_loaded():
    player = loaded_player()
    player.play_album('Band', 'Album')

    assert player.is_second_swipe_of(('album', 'Band', 'Album')) is True
    assert player.is_second_swipe_of(('album', 'Band', 'Other')) is False


def test_second_swipe_of_a_song():
    player = loaded_player('play')
    player.play_single('Songs/song.mp3')

    assert player.is_second_swipe_of('Songs/song.mp3') is True
    assert player.is_second_swipe_of(('album', 'Band', 'Album')) is False


@pytest.mark.parametrize(('state', 'action'), [('stop', True), ('pause', False)])
def test_no_second_swipe_when_stopped_or_without_an_action(state, action):
    player = loaded_player(state, action)
    player.play_single('Songs/song.mp3')

    assert player.is_second_swipe_of('Songs/song.mp3') is False


@pytest.mark.parametrize('command', ['next', 'prev'])
def test_skipping_with_an_empty_queue_does_nothing(command):
    backend = mpd_backend()
    backend.mpd_lock = nullcontext()
    backend.mpd_client = Mock()
    backend.mpd_status = {'state': 'stop', 'playlistlength': '0'}
    backend.stopped_next_action = backend._next_in_stopped_state
    backend.stopped_prev_action = backend._prev_in_stopped_state

    getattr(backend, command)()

    assert backend.mpd_client.mock_calls == []


@pytest.mark.parametrize('last_played_folder', ['', 'Stories'])
def test_start_clears_the_queue_mpd_restored(monkeypatch, last_played_folder):
    client = MagicMock()
    status = MagicMock()
    status.__getitem__.side_effect = {
        'player_status': {'last_played_folder': last_played_folder},
        'audio_folder_status': {'Stories': {}},
    }.__getitem__
    monkeypatch.setattr(mpd_module, 'nv_manager', lambda: Mock(load=Mock(return_value=status)))
    monkeypatch.setattr(mpd_module, 'cfg', MagicMock())
    monkeypatch.setattr(mpd_module.utils, 'get_config_action', Mock())
    monkeypatch.setattr(mpd_module.mpd, 'MPDClient', lambda: client)
    monkeypatch.setattr(mpd_module, 'CoverartCacheManager', Mock())
    monkeypatch.setattr(mpd_module.multitimer, 'GenericEndlessTimerClass', Mock())
    monkeypatch.setattr(PlayerMPD, 'decode_2nd_swipe_option', Mock())

    PlayerMPD()

    client.clear.assert_called_once_with()
