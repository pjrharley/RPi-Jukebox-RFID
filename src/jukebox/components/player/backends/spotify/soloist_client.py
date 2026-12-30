# RPi-Jukebox-RFID Version 3
# Copyright (c) See file LICENSE in project root folder
"""WebSocket client for the Spotify Soloist control API

Spotify Soloist (https://developer.spotify.com/documentation/soloist) is Spotify's official
headless Spotify Connect client. Started with ``--ws ADDR:PORT`` it offers a local WebSocket
API: JSON commands in, playback events out
(https://developer.spotify.com/documentation/soloist/reference/websocket-api).

The client keeps one connection open on its own thread (reconnecting when Soloist restarts)
and keeps the latest state in a cache fed by Soloist's events, so reading the state never
waits for the network. Commands are sent one at a time, because Soloist's ``command_result``
and ``error`` replies carry no request id.

The API has no authentication: Soloist must only listen on the loopback interface.
"""
import asyncio
import copy
import json
import logging
import threading
import time

from tornado.websocket import websocket_connect

from .engine import SpotifyEngineError

logger = logging.getLogger('jb.spotify.soloist')

#: Event types that are part of the documented protocol
KNOWN_EVENTS = {
    'auth_state', 'playback_state', 'track_changed', 'playback_changed', 'volume_changed',
    'device_changed', 'context_changed', 'options_changed', 'position_sync', 'queue_changed',
    'command_result', 'error',
}

#: Fields of a ``playback_state`` snapshot kept in the cache
PLAYBACK_FIELDS = ('status', 'item', 'context', 'position', 'volume', 'is_active', 'options', 'available_actions')

#: Granular update events and the one state field each of them replaces
UPDATE_EVENTS = {
    'track_changed': 'item',
    'playback_changed': 'status',
    'volume_changed': 'volume',
    'context_changed': 'context',
    'options_changed': 'options',
    'position_sync': 'position',
}


class SoloistError(SpotifyEngineError):
    """Raised when Soloist is unreachable or rejects a command."""
    pass


class SoloistClient:
    """Client for a running Soloist with the WebSocket API enabled.

    :param host: Address of the WebSocket API (Soloist's ``--ws``), must be loopback
    :param port: Port of the WebSocket API
    :param timeout: Seconds to wait for connecting and for a command's reply
    :param reconnect_interval: Seconds between connection attempts
    """

    def __init__(self, host: str = '127.0.0.1', port: int = 9090, timeout: float = 5.0,
                 reconnect_interval: float = 2.0):
        self.url = f'ws://{host}:{port}'
        self.timeout = timeout
        self.reconnect_interval = reconnect_interval
        self._state = {}
        self._condition = threading.Condition()
        #: Counts track_changed events, so callers can wait for the next track
        self._track_changes = 0
        #: Counts changes to the status buffering: Soloist does not always send track_changed for a play
        self._loads = 0
        self._command_lock = threading.Lock()
        #: Reply to the command in flight: None while waiting, else ('ok', None) or ('error', message)
        self._reply = None
        self._pending = None
        self._connection = None
        self._loop = None
        self._thread = None
        self._closing = False
        self._unknown_events = set()

    # -- connection ---------------------------------------------------------
    @property
    def connected(self) -> bool:
        return self._connection is not None

    def start(self):
        """Connect on a background thread, reconnecting whenever the connection drops."""
        if self._thread is not None:
            return
        self._closing = False
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._run_loop, name='spotify.soloist', daemon=True)
        self._thread.start()

    def close(self, timeout: float = 2.0):
        """Close the connection and stop the background thread."""
        self._closing = True
        loop, thread = self._loop, self._thread
        if loop is None or thread is None:
            return
        loop.call_soon_threadsafe(self._close_connection)
        thread.join(timeout)
        self._thread = None

    def _run_loop(self):
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._run())
        finally:
            self._loop.close()

    def _close_connection(self):
        if self._connection is not None:
            self._connection.close()

    async def _run(self):
        while not self._closing:
            try:
                connection = await asyncio.wait_for(
                    websocket_connect(self.url, max_message_size=16 * 1024 * 1024), self.timeout)
            except Exception as e:
                logger.debug(f"Cannot connect to Soloist at {self.url}: {e}")
                await asyncio.sleep(self.reconnect_interval)
                continue
            logger.info(f"Connected to Soloist at {self.url}")
            self._connection = connection
            try:
                while not self._closing:
                    message = await connection.read_message()
                    if message is None:
                        break
                    self._handle_message(message)
            finally:
                self._connection = None
                with self._condition:
                    self._state = {}
                    self._condition.notify_all()
                self._resolve(('error', 'connection to Soloist lost'))
                connection.close()
            if not self._closing:
                logger.warning("Lost connection to Soloist, reconnecting")
                await asyncio.sleep(self.reconnect_interval)

    # -- events -------------------------------------------------------------
    def _handle_message(self, message: str):
        try:
            event = json.loads(message)
            kind = event['type']
        except (ValueError, TypeError, KeyError):
            logger.warning(f"Ignoring malformed message from Soloist: {message[:200]!r}")
            return
        if kind == 'command_result':
            self._resolve(('ok', None), command=event.get('command'))
            return
        if kind == 'error':
            message = event.get('message') or 'unknown error'
            if not self._resolve(('error', message)):
                logger.warning(f"Soloist error: {message}")
            return
        if kind not in KNOWN_EVENTS and kind not in self._unknown_events:
            self._unknown_events.add(kind)
            logger.info(f"Ignoring unknown Soloist event '{kind}'")
        with self._condition:
            self._apply(kind, event)
            self._condition.notify_all()

    def _count_load(self, event: dict):
        """Count a change to the status buffering: Soloist does not always send track_changed for a play."""
        if event.get('status') == 'buffering' and self._state.get('status') != 'buffering':
            self._loads += 1

    def _apply(self, kind: str, event: dict):
        state = self._state
        self._count_load(event)
        if kind == 'auth_state':
            for key in ('logged_in', 'is_active', 'device_name'):
                if key in event:
                    state[key] = event[key]
            if not event.get('logged_in'):
                for key in PLAYBACK_FIELDS:
                    state.pop(key, None)
        elif kind == 'playback_state':
            for key in PLAYBACK_FIELDS:
                state[key] = event.get(key)
        elif kind == 'device_changed':
            state['is_active'] = event.get('is_active')
            if 'device_name' in event:
                state['device_name'] = event['device_name']
        elif kind in UPDATE_EVENTS:
            key = UPDATE_EVENTS[kind]
            state[key] = event.get(key)
            if kind == 'track_changed':
                self._track_changes += 1

    def snapshot(self) -> dict:
        """Return a copy of the cached state (empty while not connected)."""
        with self._condition:
            return copy.deepcopy(self._state)

    @property
    def track_changes(self) -> int:
        with self._condition:
            return self._track_changes

    @property
    def loads(self) -> int:
        """Number of times playback started buffering, as when ``play`` loads new content."""
        with self._condition:
            return self._loads

    def wait_for(self, predicate, timeout: float) -> bool:
        """Wait until ``predicate(state)`` is true for the cached state, at most ``timeout`` seconds."""
        with self._condition:
            return self._condition.wait_for(lambda: predicate(self._state), timeout)

    # -- commands -----------------------------------------------------------
    def _resolve(self, reply, command=None) -> bool:
        """Hand a reply to the command in flight; return False if none is waiting for it."""
        with self._condition:
            if self._pending is None or (command is not None and command != self._pending):
                return False
            self._reply = reply
            self._pending = None
            self._condition.notify_all()
            return True

    def command(self, name: str, **fields) -> None:
        """Send a control command and wait until Soloist accepted it.

        Acceptance only means Soloist dispatched the command, the state changes later.

        :raises SoloistError: if Soloist is not connected, rejects the command or does not answer
        """
        with self._command_lock:
            with self._condition:
                self._pending = name
                self._reply = None
            self._send({'type': 'command', 'command': name, **fields})
            with self._condition:
                answered = self._condition.wait_for(lambda: self._reply is not None, self.timeout)
                reply, self._reply, self._pending = self._reply, None, None
            if not answered:
                raise SoloistError(f"Soloist did not answer '{name}' within {self.timeout} s")
            if reply[0] == 'error':
                raise SoloistError(f"Soloist rejected '{name}': {reply[1]}")

    def query(self, name: str, **fields) -> None:
        """Send a query command (``get_state``, ``get_queue``, ...). Its answer arrives as an event."""
        self._send({'type': 'command', 'command': name, **fields})

    def _send(self, message: dict):
        connection, loop = self._connection, self._loop
        if connection is None or loop is None:
            raise SoloistError(f"Soloist is not connected ({self.url})")
        future = asyncio.run_coroutine_threadsafe(self._write(connection, json.dumps(message)), loop)
        try:
            future.result(self.timeout)
        except Exception as e:
            raise SoloistError(f"Sending '{message.get('command')}' to Soloist failed: {e}") from e

    @staticmethod
    async def _write(connection, text: str):
        await connection.write_message(text)


def interpolate_position(position: dict, now_ms: float = None) -> int:
    """Return the current position in ms from a Soloist position anchor.

    Soloist sends ``position_ms`` at ``timestamp_ms`` (Unix epoch ms) advancing with ``speed``.
    """
    if not position:
        return 0
    position_ms = position.get('position_ms') or 0
    timestamp_ms = position.get('timestamp_ms')
    speed = position.get('speed') or 0
    if timestamp_ms is None or not speed:
        return int(position_ms)
    if now_ms is None:
        now_ms = time.time() * 1000
    return int(position_ms + max(0, now_ms - timestamp_ms) * speed)
