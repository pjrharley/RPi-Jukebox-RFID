# RPi-Jukebox-RFID Version 3
# Copyright (c) See file LICENSE in project root folder
"""go-librespot playback engine of the Spotify backend

Adapts the go-librespot REST API (:mod:`go_librespot_client`) to the engine interface
(:mod:`engine`): maps the raw ``/status`` response to :class:`EngineState`, scales the
volume to percent and works around go-librespot quirks.
"""
from typing import Optional

from .engine import EngineState, SpotifyEngine, TrackInfo
from .go_librespot_client import GoLibrespotClient


def parse_status(raw) -> Optional[EngineState]:
    """Map a raw go-librespot ``/status`` response to an :class:`EngineState`.

    :param raw: Raw dict from :meth:`GoLibrespotClient.status`, or None
    :return: The state, or None if go-librespot has no Spotify session
    """
    if not raw:
        return None
    if raw.get('stopped'):
        state = 'stop'
    elif raw.get('paused'):
        state = 'pause'
    else:
        state = 'play'
    track = raw.get('track')
    return EngineState(
        state=state,
        shuffle=bool(raw.get('shuffle_context')),
        repeat_context=bool(raw.get('repeat_context')),
        repeat_track=bool(raw.get('repeat_track')),
        context_uri=raw.get('context_uri') or None,
        track=TrackInfo(
            uri=track.get('uri'),
            name=track.get('name'),
            artists=tuple(track.get('artist_names') or ()),
            album=track.get('album_name'),
            cover_url=track.get('album_cover_url'),
            position_ms=track.get('position') or 0,
            duration_ms=track.get('duration') or 0,
        ) if track else None,
    )


class GoLibrespotEngine(SpotifyEngine):
    """Spotify engine backed by a running go-librespot instance.

    :param client: go-librespot REST client
    """

    def __init__(self, client: GoLibrespotClient):
        self.client = client

    def player_type(self) -> str:
        return 'go-librespot'

    def status(self) -> Optional[EngineState]:
        return parse_status(self.client.status())

    def load(self, uri: str, position_ms: Optional[int] = None, skip_to_uri: Optional[str] = None,
             shuffle: Optional[bool] = None) -> None:
        if position_ms is None and skip_to_uri is None:
            self.client.load(uri)
            # shuffle_context applies to the loaded context
            if shuffle is not None:
                self.client.set_shuffle(shuffle)
            return
        # Load paused and seek first, so the start of the track or episode is not heard
        self.client.load(uri, play=False, skip_to_uri=skip_to_uri)
        if shuffle is not None:
            self.client.set_shuffle(shuffle)
        self.client.seek(position_ms or 0)
        self.client.resume()

    def resume(self) -> None:
        self.client.resume()

    def pause(self) -> None:
        self.client.pause()

    def toggle(self) -> None:
        self.client.playpause()

    def stop(self) -> None:
        # go-librespot 0.7.4 crashes when stopped while paused, and a paused player is silent
        raw = self.client.status()
        if raw and raw.get('paused'):
            return
        self.client.stop()

    def next(self) -> None:
        self.client.next()

    def prev(self) -> None:
        self.client.prev()

    def seek(self, position_ms: int) -> None:
        self.client.seek(position_ms)

    def get_volume(self) -> int:
        volume = self.client.get_volume()
        return round(100 * volume['value'] / volume['max']) if volume.get('max') else 0

    def set_volume(self, volume: int) -> None:
        maximum = self.client.get_volume().get('max') or 100
        self.client.set_volume(round(int(volume) * maximum / 100))

    def set_shuffle(self, enabled: bool) -> None:
        self.client.set_shuffle(enabled)

    def set_repeat(self, context: bool, track: bool) -> None:
        self.client.set_repeat(context=context, track=track)
