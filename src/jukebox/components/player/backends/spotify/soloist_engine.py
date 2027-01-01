# RPi-Jukebox-RFID Version 3
# Copyright (c) See file LICENSE in project root folder
"""Spotify Soloist playback engine of the Spotify backend

Adapts the Soloist WebSocket API (:mod:`soloist_client`) to the engine interface
(:mod:`engine`). Behaviour verified against Soloist 1.4.0.23:

* While another device plays on the account, Soloist reports that playback with
  ``is_active: false`` (and often an empty item). Only playback on the box itself counts,
  so an inactive Soloist is reported as stopped.
* There is no stop command: stopping pauses, and only while Soloist is the active device,
  so playback on a phone is never paused by the box.
* ``play`` with a URI activates Soloist itself. It cannot load paused or start at a track
  within a context, and seeking is refused (``seek_to_restricted``) until the new item is
  loaded. Spotify resumes episodes and shows on its side, so resuming waits for the item to
  load and only seeks if the position differs noticeably from the saved one.
* Cover URLs of contexts were seen corrupted, so only well-formed item covers are used.
"""
import logging
import time
from typing import Optional, Tuple

from .engine import EngineState, SpotifyEngine, TrackInfo
from .soloist_client import SoloistClient, SoloistError, interpolate_position

logger = logging.getLogger('jb.spotify.soloist')

STATES = {'playing': 'play', 'buffering': 'play', 'paused': 'pause'}
COVER_PREFERENCE = ('large', 'xlarge', 'default', 'small')
#: Seconds to wait for new content to load before seeking into it
LOAD_TIMEOUT = 10.0
#: Time Soloist gets to report a changed shuffle mode, in seconds
SHUFFLE_TIMEOUT = 3.0
#: Saved and server-side resume positions closer than this are not worth a seek
SEEK_TOLERANCE_MS = 3000


def _name(entity) -> Optional[str]:
    return (((entity or {}).get('decorations') or {}).get('identity') or {}).get('name') or None


def _cover_url(entity) -> Optional[str]:
    covers = (((entity or {}).get('decorations') or {}).get('visual_identity') or {}).get('cover') or []
    urls = {cover.get('size'): cover.get('url') for cover in covers if isinstance(cover, dict)}
    for size in COVER_PREFERENCE:
        url = urls.get(size)
        if isinstance(url, str) and url.startswith('https://') and url.isprintable():
            return url
    return None


def parse_item(item, position: dict = None, now_ms: float = None) -> Optional[TrackInfo]:
    """Map a Soloist track or episode entity to :class:`TrackInfo` (None for an empty item)."""
    if not item or not item.get('uri'):
        return None
    decorations = item.get('decorations') or {}
    parent = (decorations.get('parent') or {}).get('entity')
    artists = tuple(name for name in (_name(creator.get('entity')) for creator in decorations.get('creators') or []
                                      if isinstance(creator, dict)) if name)
    duration_ms = (decorations.get('playback') or {}).get('duration_ms') or 0
    position_ms = interpolate_position(position, now_ms)
    if duration_ms:
        position_ms = min(position_ms, duration_ms)
    return TrackInfo(
        uri=item['uri'],
        name=_name(item),
        artists=artists,
        album=_name(parent),
        cover_url=_cover_url(item),
        position_ms=position_ms,
        duration_ms=duration_ms,
    )


def parse_state(raw: dict, now_ms: float = None) -> Optional[EngineState]:
    """Map the cached Soloist state to an :class:`EngineState`.

    :return: None while Soloist is not paired with an account
    """
    if not raw.get('logged_in'):
        return None
    if not raw.get('is_active'):
        return EngineState(state='stop')
    state = STATES.get(raw.get('status'), 'stop')
    options = raw.get('options') or {}
    repeat = options.get('repeat')
    return EngineState(
        state=state,
        shuffle=bool(options.get('shuffle')),
        repeat_context=repeat == 'context',
        repeat_track=repeat == 'track',
        context_uri=(raw.get('context') or {}).get('uri') or None,
        track=parse_item(raw.get('item'), raw.get('position'), now_ms) if state != 'stop' else None,
    )


class SoloistEngine(SpotifyEngine):
    """Spotify engine backed by a running Spotify Soloist.

    :param client: Soloist WebSocket client
    """

    def __init__(self, client: SoloistClient):
        self.client = client
        #: Volume to restore while Soloist is muted to load content, else None
        self._muted_volume = None

    def player_type(self) -> str:
        return 'soloist'

    def start(self) -> None:
        self.client.start()

    def close(self) -> None:
        self.client.close()

    def _raw(self) -> dict:
        if not self.client.connected:
            raise SoloistError(f"Soloist is not connected ({self.client.url})")
        return self.client.snapshot()

    @property
    def paired(self) -> bool:
        """True if Soloist is connected and signed in to a Spotify account."""
        return self.session()['paired']

    def session(self) -> dict:
        if not self.client.connected:
            return {'paired': False, 'device_name': None}
        raw = self.client.snapshot()
        return {'paired': bool(raw.get('logged_in')), 'device_name': raw.get('device_name')}

    def status(self) -> Optional[EngineState]:
        return parse_state(self._raw())

    def _is_active(self) -> bool:
        return bool(self._raw().get('is_active'))

    # -- content ------------------------------------------------------------
    def load(self, uri: str, position_ms: Optional[int] = None, skip_to_uri: Optional[str] = None,
             shuffle: Optional[bool] = None) -> None:
        if shuffle is not None:
            # The content may start with the wrong item, see _apply_shuffle
            self._mute()
        try:
            self._load(uri, position_ms, skip_to_uri, shuffle)
        finally:
            self._unmute()

    def _load(self, uri: str, position_ms: Optional[int], skip_to_uri: Optional[str], shuffle: Optional[bool]) -> None:
        mark = self._load_mark()
        previous_context = self._context_uri()
        if shuffle is not None:
            self._set_shuffle_before_play(bool(shuffle))
        self.client.command('play', uri=uri)
        if shuffle is None and position_ms is None and skip_to_uri is None:
            return
        if position_ms is None and skip_to_uri is None and self._wait_until_buffering(mark) \
                and not self._needs_shuffle_correction(shuffle, previous_context == self._context_uri()):
            # The item is known before it is heard: do not cut off its start
            self._unmute()
        if not self._wait_until_loaded(mark):
            raw = self.client.snapshot()
            logger.warning(f"'{uri}' did not finish loading, resuming without seek "
                           f"(status {raw.get('status')}, actions {sorted(raw.get('available_actions') or {})})")
            return
        if shuffle is not None:
            self._apply_shuffle(uri, bool(shuffle), same_context=previous_context == self._context_uri())
        if position_ms is None and skip_to_uri is None:
            return
        current = self._current_item()
        if skip_to_uri and (current is None or current.uri != skip_to_uri):
            # Soloist cannot start within a context: play the saved item on its own
            logger.info(f"Spotify continued '{uri}' at '{current.uri if current else None}', "
                        f"playing saved '{skip_to_uri}' instead")
            mark = self._load_mark()
            self.client.command('play', uri=skip_to_uri)
            if not self._wait_until_loaded(mark):
                return
            current = self._current_item()
        if position_ms and current is not None and abs(current.position_ms - position_ms) > SEEK_TOLERANCE_MS:
            self._seek_when_allowed(position_ms)

    def _set_shuffle_before_play(self, enabled: bool) -> None:
        """Set the shuffle mode the next ``play`` starts with; Soloist may refuse it while inactive."""
        try:
            self.client.command('set_shuffle', enabled=enabled)
        except SoloistError as e:
            logger.debug(f"Shuffle not set before play: {e}")

    def _apply_shuffle(self, uri: str, enabled: bool, same_context: bool) -> None:
        """Make the content just loaded play shuffled from a random item, or in order from the first.

        Soloist loads content with the shuffle mode the previous content was loaded with, however
        long before ``play`` the mode was changed. Spotify also keeps the shuffled order of a
        context that is loaded again, until shuffle is turned on anew.
        """
        if not self._needs_shuffle_correction(enabled, same_context):
            return
        self._mute()
        if self._shuffle_mode() is enabled:
            self._change_shuffle(False)
        self._change_shuffle(enabled)
        mark = self._load_mark()
        if enabled:
            # The current item stays first in the new order, so go on to a random one
            first = (self.client.snapshot().get('item') or {}).get('uri')
            self.client.command('skip_next')
            if self._wait_until_buffering(mark, other_than=first):
                self._unmute()
                self._wait_until_loaded(mark)
                return
            # e.g. nothing to skip to
            mark = self._load_mark()
        self.client.command('play', uri=uri)
        if self._wait_until_buffering(mark):
            self._unmute()
        self._wait_until_loaded(mark)

    def _needs_shuffle_correction(self, enabled: bool, same_context: bool) -> bool:
        return self._shuffle_mode() is not enabled or (enabled and same_context)

    def _mute(self) -> None:
        """Mute Soloist's own stream until :meth:`_unmute`; the Jukebox volume stays as it is."""
        if self._muted_volume is not None:
            return
        # 0 would be left over from a load that could not unmute
        volume = self.get_volume() or 100
        try:
            self.client.command('set_volume', volume=0)
            self._muted_volume = volume
        except SoloistError as e:
            logger.debug(f"Not muted while loading: {e}")

    def _unmute(self) -> None:
        if self._muted_volume is None:
            return
        volume, self._muted_volume = self._muted_volume, None
        try:
            self.client.command('set_volume', volume=volume)
        except SoloistError as e:
            logger.warning(f"Could not restore the Soloist volume: {e}")

    def _change_shuffle(self, enabled: bool) -> None:
        self.client.command('set_shuffle', enabled=enabled)
        self.client.wait_for(lambda state: (state.get('options') or {}).get('shuffle') is enabled, SHUFFLE_TIMEOUT)

    def _context_uri(self) -> Optional[str]:
        return (self.client.snapshot().get('context') or {}).get('uri')

    def _shuffle_mode(self) -> Optional[bool]:
        options = self.client.snapshot().get('options') or {}
        return options.get('shuffle')

    def _current_item(self) -> Optional[TrackInfo]:
        raw = self.client.snapshot()
        return parse_item(raw.get('item'), raw.get('position'))

    def _load_mark(self) -> Tuple[int, int]:
        return self.client.track_changes, self.client.loads

    def _wait_until_loaded(self, mark: Tuple[int, int]) -> bool:
        """Wait for the item loaded after ``mark`` to be playing and seekable.

        Soloist reports a load with ``track_changed`` or, without it, by buffering again.
        """
        track_changes, loads = mark

        def loaded(state):
            started = self.client.track_changes > track_changes or self.client.loads > loads
            return started and state.get('status') == 'playing' and 'seek' in (state.get('available_actions') or {})
        return self.client.wait_for(loaded, LOAD_TIMEOUT)

    def _wait_until_buffering(self, mark: Tuple[int, int], other_than: Optional[str] = None) -> bool:
        """Wait for the load after ``mark`` to start: its item and shuffle mode are known, but not heard yet.

        :param other_than: URI of the item before, if the load must be of another one. Late events
            of the previous load are ignored then.
        """
        loads = mark[1]

        def buffering(state):
            return self.client.loads > loads and (
                other_than is None or (state.get('item') or {}).get('uri') != other_than)
        return self.client.wait_for(buffering, LOAD_TIMEOUT)

    def _seek_when_allowed(self, position_ms: int, attempts: int = 5):
        for attempt in range(attempts):
            try:
                self.client.command('seek', position_ms=int(position_ms))
                return
            except SoloistError as e:
                if 'seek_to_restricted' not in str(e) or attempt == attempts - 1:
                    raise
                time.sleep(0.3)

    # -- transport ----------------------------------------------------------
    def resume(self) -> None:
        self.client.command('play')

    def pause(self) -> None:
        self.client.command('pause')

    def toggle(self) -> None:
        status = self.status()
        if status is not None and status.state == 'play':
            self.pause()
        else:
            self.resume()

    def stop(self) -> None:
        raw = self._raw()
        if raw.get('is_active') and raw.get('status') in ('playing', 'buffering'):
            self.client.command('pause')

    def next(self) -> None:
        self.client.command('skip_next')

    def prev(self) -> None:
        self.client.command('skip_prev')

    def seek(self, position_ms: int) -> None:
        self._seek_when_allowed(position_ms)

    def get_volume(self) -> int:
        volume = self._raw().get('volume')
        return int(volume) if isinstance(volume, (int, float)) else 0

    def set_volume(self, volume: int) -> None:
        self.client.command('set_volume', volume=max(0, min(100, int(volume))))

    def set_shuffle(self, enabled: bool) -> None:
        self.client.command('set_shuffle', enabled=bool(enabled))

    def set_repeat(self, context: bool, track: bool) -> None:
        # Soloist sets the repeat mode with two commands, in an order that avoids both being on
        if track:
            self.client.command('set_repeat_context', enabled=False)
            self.client.command('set_repeat_track', enabled=True)
        else:
            self.client.command('set_repeat_track', enabled=False)
            self.client.command('set_repeat_context', enabled=bool(context))
