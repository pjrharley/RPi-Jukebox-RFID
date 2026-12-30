"""Tests of the Soloist WebSocket client against a local fake Soloist server."""
import asyncio
import json
import threading

import pytest
import tornado.web
import tornado.websocket
from tornado.httpserver import HTTPServer
from tornado.netutil import bind_sockets

from components.player.backends.spotify.soloist_client import SoloistClient, SoloistError, interpolate_position

AUTH = {'type': 'auth_state', 'logged_in': True, 'is_active': False, 'device_name': 'Test Speaker'}
PLAYBACK = {
    'type': 'playback_state', 'status': 'paused',
    'item': {'uri': 'spotify:track:T', 'entity_type': 'track', 'decorations': {'identity': {'name': 'Song'}}},
    'context': {'uri': 'spotify:album:A', 'entity_type': 'album', 'decorations': {}},
    'position': {'position_ms': 1000, 'timestamp_ms': 1795816283111, 'speed': 0},
    'volume': 40, 'is_active': False,
    'options': {'shuffle': False, 'repeat': 'off'},
    'available_actions': {'play': {}, 'seek': {}},
}


class FakeSoloist:
    """A WebSocket server speaking the Soloist protocol, run on its own thread."""

    def __init__(self):
        self.received = []
        self.greeting = [AUTH, PLAYBACK]
        #: Maps a command name to the messages sent in reply (default: command_result)
        self.replies = {}
        self.handlers = []
        self.loop = asyncio.new_event_loop()
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        assert self.ready.wait(5)

    def _run(self):
        asyncio.set_event_loop(self.loop)
        server = self

        class Handler(tornado.websocket.WebSocketHandler):
            def open(self):
                server.handlers.append(self)
                for message in server.greeting:
                    self.write_message(json.dumps(message))

            def on_message(self, message):
                command = json.loads(message)
                server.received.append(command)
                name = command.get('command')
                for reply in server.replies.get(name, [{'type': 'command_result', 'command': name}]):
                    self.write_message(json.dumps(reply))

            def on_close(self):
                server.handlers.remove(self)

        sockets = bind_sockets(0, '127.0.0.1')
        self.port = sockets[0].getsockname()[1]
        self.http = HTTPServer(tornado.web.Application([(r'/', Handler)]))
        self.http.add_sockets(sockets)
        self.ready.set()
        self.loop.run_forever()

    def call(self, function):
        """Run ``function`` on the server thread and wait for it."""
        done = threading.Event()

        def run():
            function()
            done.set()
        self.loop.call_soon_threadsafe(run)
        assert done.wait(5)

    def broadcast(self, message):
        self.call(lambda: [handler.write_message(json.dumps(message)) for handler in self.handlers])

    def drop_connections(self):
        self.call(lambda: [handler.close() for handler in list(self.handlers)])

    def stop(self):
        self.call(self.http.stop)
        self.loop.call_soon_threadsafe(self.loop.stop)
        self.thread.join(5)


@pytest.fixture
def server():
    server = FakeSoloist()
    yield server
    server.stop()


@pytest.fixture
def client(server):
    client = SoloistClient(port=server.port, timeout=2.0, reconnect_interval=0.1)
    client.start()
    assert client.wait_for(lambda state: 'status' in state, 5)
    yield client
    client.close()


def test_state_cache_follows_events(server, client):
    assert client.connected
    assert client.snapshot()['device_name'] == 'Test Speaker'
    assert client.snapshot()['status'] == 'paused'

    server.broadcast({'type': 'device_changed', 'is_active': True, 'device_name': 'Test Speaker'})
    server.broadcast({'type': 'playback_changed', 'status': 'playing'})
    server.broadcast({'type': 'volume_changed', 'volume': 100})
    server.broadcast({'type': 'track_changed', 'item': {'uri': 'spotify:track:NEXT'}})

    assert client.wait_for(lambda state: (state.get('item') or {}).get('uri') == 'spotify:track:NEXT', 5)
    state = client.snapshot()
    assert (state['is_active'], state['status'], state['volume']) == (True, 'playing', 100)
    assert client.track_changes == 1


def test_loads_count_each_start_of_buffering(server, client):
    # Soloist does not always send track_changed when play loads content, but always buffers
    server.broadcast({'type': 'playback_changed', 'status': 'buffering'})
    server.broadcast({'type': 'playback_state', 'status': 'buffering'})
    server.broadcast({'type': 'playback_state', 'status': 'playing'})
    server.broadcast({'type': 'playback_state', 'status': 'buffering'})

    assert client.wait_for(lambda state: client.loads == 2, 5)
    assert client.track_changes == 0


def test_logout_clears_playback_state(server, client):
    server.broadcast({'type': 'auth_state', 'logged_in': False, 'is_active': False, 'device_name': 'Test Speaker'})

    assert client.wait_for(lambda state: state.get('logged_in') is False, 5)
    assert 'status' not in client.snapshot()


def test_command_waits_for_result(server, client):
    client.command('seek', position_ms=1234)

    assert server.received == [{'type': 'command', 'command': 'seek', 'position_ms': 1234}]


def test_rejected_command_raises(server, client):
    server.replies['play'] = [{'type': 'error', 'message': 'play requires a valid playable Spotify URI'}]

    with pytest.raises(SoloistError, match='valid playable'):
        client.command('play', uri='spotify:audiobook:B')


def test_unanswered_command_raises(server, client):
    server.replies['pause'] = []
    client.timeout = 0.2

    with pytest.raises(SoloistError, match='did not answer'):
        client.command('pause')


def test_unknown_and_malformed_messages_are_ignored(server, client):
    server.broadcast({'type': 'future_event', 'value': 1})
    server.call(lambda: [handler.write_message('not json') for handler in server.handlers])
    server.broadcast({'type': 'volume_changed', 'volume': 7})

    assert client.wait_for(lambda state: state.get('volume') == 7, 5)


def test_reconnects_after_soloist_restart(server, client):
    server.greeting = [AUTH, {**PLAYBACK, 'volume': 55}]
    server.drop_connections()

    assert client.wait_for(lambda state: state.get('volume') == 55, 5)
    assert client.connected


def test_not_connected_raises():
    client = SoloistClient(port=1)
    assert not client.connected
    with pytest.raises(SoloistError, match='not connected'):
        client.command('play')


@pytest.mark.parametrize(('position', 'expected'), [
    (None, 0),
    ({'position_ms': 5000, 'timestamp_ms': 1000, 'speed': 0}, 5000),
    ({'position_ms': 5000, 'timestamp_ms': 1000, 'speed': 1}, 7000),
    ({'position_ms': 5000, 'timestamp_ms': 1000, 'speed': 1.5}, 8000),
    # A clock running behind the anchor never moves backwards
    ({'position_ms': 5000, 'timestamp_ms': 9000, 'speed': 1}, 5000),
])
def test_interpolate_position(position, expected):
    assert interpolate_position(position, now_ms=3000) == expected
