from unittest.mock import Mock, call

import pytest

from components.player.backends.spotify.engine import EngineState, SpotifyEngineError, TrackInfo
from components.player.backends.spotify.go_librespot_client import GoLibrespotError
from components.player.backends.spotify.go_librespot_engine import GoLibrespotEngine, parse_status


def make_engine(raw=None):
    client = Mock()
    client.status.return_value = raw
    return GoLibrespotEngine(client)


def test_errors_are_engine_errors():
    assert issubclass(GoLibrespotError, SpotifyEngineError)


@pytest.mark.parametrize('raw', [None, {}])
def test_no_session_has_no_state(raw):
    assert parse_status(raw) is None


def test_parse_status_normalizes_track_and_modes():
    raw = {
        'paused': True,
        'shuffle_context': True,
        'repeat_track': True,
        'context_uri': 'spotify:album:AID',
        'track': {'uri': 'spotify:track:T', 'name': 'Song', 'artist_names': ['A1', 'A2'], 'album_name': 'Album',
                  'album_cover_url': 'https://img/cover.jpg', 'position': 1000, 'duration': None},
    }
    assert parse_status(raw) == EngineState(
        state='pause', shuffle=True, repeat_context=False, repeat_track=True, context_uri='spotify:album:AID',
        track=TrackInfo(uri='spotify:track:T', name='Song', artists=('A1', 'A2'), album='Album',
                        cover_url='https://img/cover.jpg', position_ms=1000, duration_ms=0),
    )


@pytest.mark.parametrize(('raw', 'state'), [
    ({'stopped': True, 'paused': True}, 'stop'),
    ({'stopped': False, 'paused': False}, 'play'),
])
def test_parse_status_state(raw, state):
    assert parse_status(raw).state == state
    assert parse_status(raw).track is None


def test_load_plays_from_the_start():
    engine = make_engine()
    engine.load('spotify:album:AID')
    assert engine.client.method_calls == [call.load('spotify:album:AID')]


def test_load_at_position_loads_paused_and_seeks_first():
    engine = make_engine()
    engine.load('spotify:show:S', position_ms=61000, skip_to_uri='spotify:episode:E')
    assert engine.client.method_calls == [
        call.load('spotify:show:S', play=False, skip_to_uri='spotify:episode:E'),
        call.seek(61000),
        call.resume(),
    ]


def test_stop_skips_paused_player():
    # go-librespot 0.7.4 panics on /player/stop while paused
    engine = make_engine({'paused': True})
    engine.stop()
    engine.client.stop.assert_not_called()


def test_volume_without_max_is_zero():
    engine = make_engine()
    engine.client.get_volume.return_value = {'value': 3, 'max': 0}
    assert engine.get_volume() == 0


def test_player_type():
    assert make_engine().player_type() == 'go-librespot'
