# RPi-Jukebox-RFID Version 3
# Copyright (c) See file LICENSE in project root folder
"""Playback engine interface of the Spotify backend

The Spotify backend (:class:`SpotifyBackend`) owns everything that is the same for every way
of playing Spotify: resume of podcasts and audiobooks, Spotify Connect detection, the library
and the Web API. The actual playback is delegated to an *engine*, a local Spotify Connect
client the backend controls, such as go-librespot (:mod:`go_librespot_engine`).

An engine reports its state in the engine-neutral :class:`EngineState` and takes positions in
milliseconds and volumes in percent. Engine failures raise :class:`SpotifyEngineError`.
"""
from dataclasses import dataclass, field
from typing import Optional, Tuple


class SpotifyEngineError(Exception):
    """Raised when the playback engine is unreachable or rejects a request."""
    pass


@dataclass(frozen=True)
class TrackInfo:
    """The track or episode an engine is playing."""
    uri: Optional[str] = None
    name: Optional[str] = None
    artists: Tuple[str, ...] = field(default_factory=tuple)
    album: Optional[str] = None
    cover_url: Optional[str] = None
    position_ms: int = 0
    duration_ms: int = 0


@dataclass(frozen=True)
class EngineState:
    """Engine-neutral playback state."""
    #: ``'play'``, ``'pause'`` or ``'stop'``
    state: str = 'stop'
    shuffle: bool = False
    repeat_context: bool = False
    repeat_track: bool = False
    context_uri: Optional[str] = None
    track: Optional[TrackInfo] = None


class SpotifyEngine:
    """Interface of a Spotify playback engine.

    All methods may raise :class:`SpotifyEngineError`.
    """

    def player_type(self) -> str:
        """Return the engine name (and version, if known) reported as player type."""
        raise NotImplementedError

    def start(self) -> None:
        """Start background work, e.g. a connection to the engine. Optional."""

    def close(self) -> None:
        """Stop background work started by :meth:`start`. Optional."""

    def session(self) -> dict:
        """Return ``{'paired': bool or None, 'device_name': str or None}`` without raising.

        ``paired`` tells whether the engine is signed in to a Spotify account, None if the
        engine cannot tell. Called on every status poll, so it must not block.
        """
        return {'paired': None, 'device_name': None}

    def status(self) -> Optional[EngineState]:
        """Return the playback state, or ``None`` while the engine has no Spotify session."""
        raise NotImplementedError

    def load(self, uri: str, position_ms: Optional[int] = None, skip_to_uri: Optional[str] = None,
             shuffle: Optional[bool] = None) -> None:
        """Start playing a Spotify URI.

        :param uri: Canonical ``spotify:<type>:<id>`` URI
        :param position_ms: Start at this position instead of the beginning (used to resume)
        :param skip_to_uri: Track or episode within the ``uri`` context to start at
        :param shuffle: Play the context shuffled (True) or in order (False), or leave the
            shuffle mode as it is (None). Engines apply it so that it holds for the new context.
        """
        raise NotImplementedError

    def resume(self) -> None:
        raise NotImplementedError

    def pause(self) -> None:
        raise NotImplementedError

    def toggle(self) -> None:
        """Toggle between play and pause."""
        raise NotImplementedError

    def stop(self) -> None:
        raise NotImplementedError

    def next(self) -> None:
        raise NotImplementedError

    def prev(self) -> None:
        raise NotImplementedError

    def seek(self, position_ms: int) -> None:
        """Seek to an absolute position in the current track."""
        raise NotImplementedError

    def get_volume(self) -> int:
        """Return the engine volume in percent."""
        raise NotImplementedError

    def set_volume(self, volume: int) -> None:
        """Set the engine volume in percent."""
        raise NotImplementedError

    def set_shuffle(self, enabled: bool) -> None:
        raise NotImplementedError

    def set_repeat(self, context: bool, track: bool) -> None:
        """Set the repeat mode: repeat the whole context, the current track, or nothing."""
        raise NotImplementedError
