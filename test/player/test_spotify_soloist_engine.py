"""Tests of the Soloist engine with a scripted client.

The payloads are trimmed from a recording of Soloist 1.4.0.23.
"""
import copy
import threading
from unittest.mock import Mock

import pytest

import jukebox.publishing as publishing

from components.player.backends.spotify import SpotifyBackend
from components.player.backends.spotify.engine import EngineState, TrackInfo
from components.player.backends.spotify.soloist_client import SoloistError
from components.player.backends.spotify import soloist_engine
from components.player.backends.spotify.soloist_engine import SoloistEngine, parse_item, parse_state

COVERS = [
    {'url': 'https://i.scdn.co/image/small', 'size': 'small'},
    {'url': 'https://i.scdn.co/image/default', 'size': 'default'},
    {'url': 'https://i.scdn.co/image/large', 'size': 'large'},
]
TRACK = {
    'uri': 'spotify:track:7s1qpqm8n0r0FXyvgKSeqM', 'entity_type': 'track',
    'decorations': {
        'identity': {'name': 'Heaven on High'},
        'visual_identity': {'cover': COVERS},
        'parent': {'entity': {'uri': 'spotify:album:47qRIlDca3KNMA0WZMtIXR', 'entity_type': 'album',
                              'decorations': {'identity': {'name': 'A Pale White Dot'}}}},
        'creators': [{'entity': {'uri': 'spotify:artist:6d24kC5fxHFOSEAmjQPPhc', 'entity_type': 'artist',
                                 'decorations': {'identity': {'name': 'Periphery'}}}}],
        'playback': {'duration_ms': 260000, 'content_ratings': []},
    },
}
EPISODE = {
    'uri': 'spotify:episode:EP', 'entity_type': 'episode',
    'decorations': {
        'identity': {'name': 'Episode 1'},
        'visual_identity': {'cover': COVERS},
        # Episodes name their show, without a URI
        'parent': {'entity': {'entity_type': '', 'decorations': {'identity': {'name': 'A Podcast'}}}},
        'playback': {'duration_ms': 3600000, 'content_ratings': []},
    },
}
ACTIVE = {
    'logged_in': True, 'is_active': True, 'device_name': 'Test Speaker',
    'status': 'playing', 'item': TRACK,
    'context': {'uri': 'spotify:playlist:37i9dQZF1EIWfqIR9Ng94A', 'entity_type': 'playlist',
                'decorations': {'identity': {'name': 'Periphery Mix'}}},
    'position': {'position_ms': 220306, 'timestamp_ms': 1795816283111, 'speed': 0},
    'volume': 100,
    'options': {'shuffle': True, 'repeat': 'off', 'playback_speed': 1, 'modes': {'context_enhancement': 'NONE'}},
    'available_actions': {'pause': {}, 'seek': {}, 'skip_next': {}},
}


class ScriptedClient:
    """Stands in for SoloistClient: records commands and applies scripted state changes."""

    url = 'ws://127.0.0.1:9090'

    def __init__(self, state=None, connected=True):
        self.state = copy.deepcopy(state if state is not None else ACTIVE)
        self.connected = connected
        self.track_changes = 0
        self.loads = 0
        self.commands = []
        #: Maps a command name to a function(client, fields) run when the command is sent
        self.effects = {}
        self.start = Mock()
        self.close = Mock()

    def snapshot(self):
        return copy.deepcopy(self.state)

    def wait_for(self, predicate, timeout):
        return predicate(self.state)

    def command(self, name, **fields):
        self.commands.append((name, fields))
        effect = self.effects.get(name)
        if effect is not None:
            effect(self, fields)


def loads(item, position_ms=0):
    """Effect of a ``play`` that loads ``item`` and starts it at ``position_ms``."""
    def effect(client, fields):
        client.state.update(status='playing', item=item, available_actions={'seek': {}},
                            position={'position_ms': position_ms, 'timestamp_ms': 0, 'speed': 0})
        client.track_changes += 1
    return effect


def make_engine(state=None, **kwargs):
    return SoloistEngine(ScriptedClient(state, **kwargs))


def test_parse_active_track():
    assert parse_state(ACTIVE) == EngineState(
        state='play', shuffle=True, repeat_context=False, repeat_track=False,
        context_uri='spotify:playlist:37i9dQZF1EIWfqIR9Ng94A',
        track=TrackInfo(uri='spotify:track:7s1qpqm8n0r0FXyvgKSeqM', name='Heaven on High', artists=('Periphery',),
                        album='A Pale White Dot', cover_url='https://i.scdn.co/image/large',
                        position_ms=220306, duration_ms=260000),
    )


def test_unpaired_soloist_has_no_session():
    assert parse_state({}) is None
    assert parse_state({'logged_in': False}) is None


def test_playback_on_another_device_is_stopped():
    # Soloist reports the account's playback elsewhere as playing with an empty item
    state = {**ACTIVE, 'is_active': False, 'item': {'uri': '', 'entity_type': '', 'decorations': {}}}
    assert parse_state(state) == EngineState(state='stop')


@pytest.mark.parametrize(('status', 'expected'), [
    ('playing', 'play'), ('buffering', 'play'), ('paused', 'pause'), ('idle', 'stop'), (None, 'stop')])
def test_status_mapping(status, expected):
    state = parse_state({**ACTIVE, 'status': status})
    assert state.state == expected
    assert (state.track is None) is (expected == 'stop')


@pytest.mark.parametrize(('repeat', 'context', 'track'), [
    ('off', False, False), ('context', True, False), ('track', False, True)])
def test_repeat_mapping(repeat, context, track):
    state = parse_state({**ACTIVE, 'options': {'repeat': repeat}})
    assert (state.repeat_context, state.repeat_track) == (context, track)


def test_episode_uses_show_name_as_album():
    track = parse_item(EPISODE)
    assert (track.name, track.album, track.artists) == ('Episode 1', 'A Podcast', ())


def test_position_is_interpolated_and_capped():
    position = {'position_ms': 250000, 'timestamp_ms': 1000, 'speed': 1}
    assert parse_item(TRACK, position, now_ms=6000).position_ms == 255000
    assert parse_item(TRACK, position, now_ms=60000).position_ms == 260000


def test_corrupted_cover_urls_are_ignored():
    corrupted = copy.deepcopy(TRACK)
    corrupted['decorations']['visual_identity']['cover'] = [
        {'url': 'https://i.scdn.co/image/�gec\u0000\u0000_', 'size': 'large'},
        {'url': 'https://i.scdn.co/image/default', 'size': 'default'},
    ]
    assert parse_item(corrupted).cover_url == 'https://i.scdn.co/image/default'
    del corrupted['decorations']['visual_identity']
    assert parse_item(corrupted).cover_url is None


def test_empty_item_is_no_track():
    assert parse_item({'uri': '', 'decorations': {}}) is None
    assert parse_item(None) is None


def test_disconnected_status_raises():
    with pytest.raises(SoloistError, match='not connected'):
        make_engine(connected=False).status()


def test_load_plays_uri():
    engine = make_engine()
    engine.load('spotify:album:A')
    assert engine.client.commands == [('play', {'uri': 'spotify:album:A'})]


def buffers_then_plays(item):
    """Effect of a ``play`` that loads ``item`` without track_changed, as Soloist often does."""
    def effect(client, fields):
        client.state.update(status='playing', item=item, available_actions={'seek': {}})
        client.loads += 1
    return effect


def sets_shuffle(client, fields):
    client.state.setdefault('options', {})['shuffle'] = fields['enabled']


def playback_commands(engine):
    """The commands sent, without muting."""
    return [command for command in engine.client.commands if command[0] != 'set_volume']


def test_load_sets_shuffle_before_play():
    engine = make_engine()
    engine.client.effects['play'] = buffers_then_plays(TRACK)
    engine.client.effects['set_shuffle'] = sets_shuffle

    engine.load('spotify:album:A', shuffle=False)

    # Set before play, so a shuffled context starts on a random track
    assert playback_commands(engine) == [('set_shuffle', {'enabled': False}), ('play', {'uri': 'spotify:album:A'})]


def loads_context(uri, shuffle=None):
    """Effect of a ``play`` that loads a context, with the shuffle mode Soloist starts it in."""
    def effect(client, fields):
        buffers_then_plays(TRACK)(client, fields)
        client.state['context'] = {'uri': uri}
        if shuffle is not None:
            client.state['options']['shuffle'] = shuffle
            client.effects['play'] = loads_context(uri)
    return effect


def skips(client, fields):
    client.loads += 1
    client.state['item'] = {**TRACK, 'uri': 'spotify:track:NEXT'}


def test_album_loaded_shuffled_starts_again_in_order():
    engine = make_engine()
    engine.client.effects['set_shuffle'] = sets_shuffle
    # Soloist starts content with the mode of the previous content
    engine.client.effects['play'] = loads_context('spotify:album:A', shuffle=True)

    engine.load('spotify:album:A', shuffle=False)

    assert playback_commands(engine) == [
        ('set_shuffle', {'enabled': False}),
        ('play', {'uri': 'spotify:album:A'}),
        ('set_shuffle', {'enabled': False}),
        ('play', {'uri': 'spotify:album:A'}),
    ]


def test_playlist_loaded_in_order_is_shuffled_and_skips_the_first_song():
    engine = make_engine()
    engine.client.effects['set_shuffle'] = sets_shuffle
    engine.client.effects['play'] = loads_context('spotify:playlist:P', shuffle=False)
    engine.client.effects['skip_next'] = skips

    engine.load('spotify:playlist:P', shuffle=True)

    assert playback_commands(engine) == [
        ('set_shuffle', {'enabled': True}),
        ('play', {'uri': 'spotify:playlist:P'}),
        ('set_shuffle', {'enabled': True}),
        ('skip_next', {}),
    ]


def test_other_playlist_loaded_shuffled_is_left_alone():
    engine = make_engine()
    engine.client.effects['set_shuffle'] = sets_shuffle
    engine.client.effects['play'] = loads_context('spotify:playlist:P', shuffle=True)

    engine.load('spotify:playlist:P', shuffle=True)

    assert [name for name, _ in playback_commands(engine)] == ['set_shuffle', 'play']


def test_same_playlist_again_gets_a_new_order():
    engine = make_engine()
    context = ACTIVE['context']['uri']
    engine.client.effects['set_shuffle'] = sets_shuffle
    engine.client.effects['play'] = loads_context(context, shuffle=True)
    engine.client.effects['skip_next'] = skips

    engine.load(context, shuffle=True)

    assert playback_commands(engine) == [
        ('set_shuffle', {'enabled': True}),
        ('play', {'uri': context}),
        ('set_shuffle', {'enabled': False}),
        ('set_shuffle', {'enabled': True}),
        ('skip_next', {}),
    ]


def test_playlist_without_a_next_song_plays_again():
    engine = make_engine()
    engine.client.effects['set_shuffle'] = sets_shuffle
    engine.client.effects['play'] = loads_context('spotify:playlist:P', shuffle=False)

    engine.load('spotify:playlist:P', shuffle=True)

    assert [name for name, _ in playback_commands(engine)] == [
        'set_shuffle', 'play', 'set_shuffle', 'skip_next', 'play']


def test_load_plays_even_if_shuffle_is_refused_before_play():
    engine = make_engine()

    def refuse(client, fields):
        if not any(name == 'play' for name, _ in client.commands):
            raise SoloistError('not active')
        sets_shuffle(client, fields)
    engine.client.effects['set_shuffle'] = refuse
    engine.client.effects['play'] = loads_context('spotify:playlist:P')
    engine.client.effects['skip_next'] = skips
    engine.client.state['options']['shuffle'] = False

    engine.load('spotify:playlist:P', shuffle=True)

    assert [name for name, _ in playback_commands(engine)] == ['set_shuffle', 'play', 'set_shuffle', 'skip_next']
    assert engine.client.state['options']['shuffle'] is True


def test_content_that_starts_right_is_unmuted_before_it_is_heard():
    engine = make_engine()
    engine.client.effects['set_shuffle'] = sets_shuffle
    engine.client.effects['play'] = loads_context('spotify:album:A', shuffle=False)
    engine.client.state['volume'] = 80

    engine.load('spotify:album:A', shuffle=False)

    assert engine.client.commands == [
        ('set_volume', {'volume': 0}),
        ('set_shuffle', {'enabled': False}),
        ('play', {'uri': 'spotify:album:A'}),
        ('set_volume', {'volume': 80}),
    ]


def test_wrong_item_stays_muted_until_it_is_replaced():
    engine = make_engine()
    engine.client.effects['set_shuffle'] = sets_shuffle
    engine.client.effects['play'] = loads_context('spotify:playlist:P', shuffle=False)
    engine.client.effects['skip_next'] = skips

    engine.load('spotify:playlist:P', shuffle=True)

    names = [name for name, _ in engine.client.commands]
    assert names == ['set_volume', 'set_shuffle', 'play', 'set_shuffle', 'skip_next', 'set_volume']
    assert engine.client.commands[-1] == ('set_volume', {'volume': 100})


def test_volume_is_restored_when_loading_fails():
    engine = make_engine()

    def fail(client, fields):
        raise SoloistError('no such content')
    engine.client.effects['play'] = fail

    with pytest.raises(SoloistError):
        engine.load('spotify:album:A', shuffle=False)

    assert engine.client.commands[-1] == ('set_volume', {'volume': 100})


def test_load_without_a_shuffle_mode_is_not_muted():
    engine = make_engine()
    engine.load('spotify:track:T')
    assert engine.client.commands == [('play', {'uri': 'spotify:track:T'})]


def test_resume_waits_for_a_load_without_track_changed():
    engine = make_engine()

    def effect(client, fields):
        client.state.update(status='playing', item=EPISODE, available_actions={'seek': {}},
                            position={'position_ms': 0, 'timestamp_ms': 0, 'speed': 0})
        client.loads += 1
    engine.client.effects['play'] = effect

    engine.load('spotify:episode:EP', position_ms=61000)

    assert engine.client.commands == [('play', {'uri': 'spotify:episode:EP'}), ('seek', {'position_ms': 61000})]


def test_resume_seeks_when_spotify_starts_elsewhere():
    engine = make_engine()
    engine.client.effects['play'] = loads(EPISODE, position_ms=0)

    engine.load('spotify:episode:EP', position_ms=61000)

    assert engine.client.commands == [('play', {'uri': 'spotify:episode:EP'}), ('seek', {'position_ms': 61000})]


def test_resume_keeps_spotify_position_when_close():
    # Spotify resumes episodes on its side, a seek would only be audible
    engine = make_engine()
    engine.client.effects['play'] = loads(EPISODE, position_ms=60000)

    engine.load('spotify:episode:EP', position_ms=61000)

    assert engine.client.commands == [('play', {'uri': 'spotify:episode:EP'})]


def test_resume_show_at_the_episode_spotify_picked():
    engine = make_engine()
    engine.client.effects['play'] = loads(EPISODE, position_ms=61000)

    engine.load('spotify:show:S', position_ms=61000, skip_to_uri='spotify:episode:EP')

    assert engine.client.commands == [('play', {'uri': 'spotify:show:S'})]


def test_resume_show_plays_saved_episode_when_spotify_picked_another():
    engine = make_engine()
    other = {**EPISODE, 'uri': 'spotify:episode:OTHER'}
    engine.client.effects['play'] = lambda client, fields: loads(
        EPISODE if fields['uri'] == 'spotify:episode:EP' else other, position_ms=0)(client, fields)

    engine.load('spotify:show:S', position_ms=61000, skip_to_uri='spotify:episode:EP')

    assert engine.client.commands == [
        ('play', {'uri': 'spotify:show:S'}),
        ('play', {'uri': 'spotify:episode:EP'}),
        ('seek', {'position_ms': 61000}),
    ]


def test_resume_without_load_does_not_seek():
    engine = make_engine()
    engine.load('spotify:episode:EP', position_ms=61000)
    assert engine.client.commands == [('play', {'uri': 'spotify:episode:EP'})]


def test_seek_retries_while_restricted(monkeypatch):
    monkeypatch.setattr(soloist_engine.time, 'sleep', Mock())
    engine = make_engine()
    attempts = iter([SoloistError("Soloist rejected 'seek': seek failed: seek_to_restricted"), None])

    def effect(client, fields):
        error = next(attempts)
        if error:
            raise error
    engine.client.effects['seek'] = effect

    engine.seek(5000)

    assert engine.client.commands == [('seek', {'position_ms': 5000})] * 2


def test_seek_raises_other_errors():
    engine = make_engine()

    def effect(client, fields):
        raise SoloistError('nope')
    engine.client.effects['seek'] = effect

    with pytest.raises(SoloistError, match='nope'):
        engine.seek(5000)


@pytest.mark.parametrize(('state', 'commands'), [
    (ACTIVE, [('pause', {})]),
    ({**ACTIVE, 'status': 'paused'}, []),
    # Never pause playback on another device
    ({**ACTIVE, 'is_active': False}, []),
])
def test_stop_pauses_own_playback_only(state, commands):
    engine = make_engine(state)
    engine.stop()
    assert engine.client.commands == commands


@pytest.mark.parametrize(('status', 'command'), [('playing', 'pause'), ('paused', 'play')])
def test_toggle(status, command):
    engine = make_engine({**ACTIVE, 'status': status})
    engine.toggle()
    assert engine.client.commands == [(command, {})]


@pytest.mark.parametrize(('context', 'track', 'commands'), [
    (False, False, [('set_repeat_track', {'enabled': False}), ('set_repeat_context', {'enabled': False})]),
    (True, False, [('set_repeat_track', {'enabled': False}), ('set_repeat_context', {'enabled': True})]),
    (False, True, [('set_repeat_context', {'enabled': False}), ('set_repeat_track', {'enabled': True})]),
])
def test_repeat_command_order(context, track, commands):
    engine = make_engine()
    engine.set_repeat(context=context, track=track)
    assert engine.client.commands == commands


def test_transport_and_volume_commands():
    engine = make_engine()
    engine.resume()
    engine.pause()
    engine.next()
    engine.prev()
    engine.set_shuffle(True)
    engine.set_volume(150)

    assert engine.client.commands == [
        ('play', {}), ('pause', {}), ('skip_next', {}), ('skip_prev', {}),
        ('set_shuffle', {'enabled': True}), ('set_volume', {'volume': 100}),
    ]
    assert engine.get_volume() == 100


def test_lifecycle_and_identity():
    engine = make_engine()
    engine.start()
    engine.close()
    engine.client.start.assert_called_once_with()
    engine.client.close.assert_called_once_with()
    assert engine.player_type() == 'soloist'
    assert engine.paired
    assert not make_engine({}).paired


def test_backend_publishes_soloist_status_and_detects_connect_playback(monkeypatch):
    publisher = Mock()
    monkeypatch.setattr(publishing, 'get_publisher', Mock(return_value=publisher))
    # Run the Spotify Connect handover thread inline
    monkeypatch.setattr(threading, 'Thread', lambda target, **kwargs: Mock(start=target))
    engine = make_engine({**ACTIVE, 'is_active': False})
    backend = SpotifyBackend(engine)
    backend.on_external_playback = Mock()

    backend._status_poll()
    assert backend.playerstatus()['state'] == 'stop'

    # Someone picks the box in the Spotify app
    engine.client.state['is_active'] = True
    backend._status_poll()

    assert backend.on_external_playback.call_count == 1
    status = backend.playerstatus()
    assert (status['state'], status['title'], status['artist'], status['provider']) == (
        'play', 'Heaven on High', 'Periphery', 'spotify')
    assert backend.get_player_type_and_version() == 'soloist'


def test_session_reports_pairing():
    assert make_engine().session() == {'paired': True, 'device_name': 'Test Speaker'}
    assert make_engine({'logged_in': False, 'device_name': 'Test Speaker'}).session()['paired'] is False
    assert make_engine(connected=False).session() == {'paired': False, 'device_name': None}


def test_backend_announces_pairing_changes(monkeypatch):
    monkeypatch.setattr(publishing, 'get_publisher', Mock(return_value=Mock()))
    engine = make_engine({'logged_in': False, 'device_name': 'Test Speaker'})
    backend = SpotifyBackend(engine)
    backend.on_session_change = Mock()

    backend._status_poll()
    assert backend.session() == {'connected': True, 'paired': False, 'device_name': 'Test Speaker'}
    assert backend.on_session_change.call_count == 1

    backend._status_poll()
    assert backend.on_session_change.call_count == 1

    # Someone picks the box in the Spotify app for the first time
    engine.client.state['logged_in'] = True
    backend._status_poll()
    assert backend.session()['paired'] is True
    assert backend.on_session_change.call_count == 2

    # Soloist stops
    engine.client.connected = False
    backend._status_poll()
    assert backend.session() == {'connected': False, 'paired': False, 'device_name': None}
    assert backend.on_session_change.call_count == 3


def test_failing_session_callback_does_not_break_the_poll(monkeypatch):
    monkeypatch.setattr(publishing, 'get_publisher', Mock(return_value=Mock()))
    backend = SpotifyBackend(make_engine())
    backend.on_session_change = Mock(side_effect=RuntimeError('publisher down'))

    backend._status_poll()

    assert backend.playerstatus()['state'] == 'play'
