# RPi-Jukebox-RFID Version 3
# Copyright (c) See file LICENSE in project root folder
"""Spotify player backend

Implements the player backend contract (see ``documentation/developers/player-backends.md``)
for Spotify. The backend is registered with the player coordinator as ``spotify``;
cards, the Web App and all other components keep talking to ``player.ctrl``.

## Features

* Playback of Spotify tracks, albums, playlists, podcasts and audiobooks through
  ``play_single`` and ``play_album`` with ``provider='spotify'`` and the Spotify URI
  as content URI
* Podcasts, audiobooks and single episodes resume where they stopped (see :mod:`resume`)
* Albums, playlists, artists and Liked Songs start shuffled or in order: from their own
  setting (see :mod:`components.player.content_settings`), else from the default for their type.
  The shuffle button only changes the current session.
* Transport controls, seek, shuffle and repeat through the playback engine
* Status polling of the engine; ``playerstatus`` is published in the same shape
  as the MPD backend, but only while this backend is active
* Library source with the user's playlists, saved albums, Liked Songs, podcasts and
  audiobooks (Spotify Web API)
* Spotify Connect playback started from another device selects this backend,
  so the coordinator stops the previously active backend

## Publishes

* playerstatus (while active)

## Integration

Playback runs on a local Spotify Connect **engine** (see :mod:`engine`), currently
**go-librespot** (:mod:`go_librespot_engine`). Library browsing and cover art use the
Spotify **Web API** via spotipy (see :mod:`web_api`) and are optional: without Web API
authorization, cards and playback keep working, only the library listings stay empty.
"""
import logging
import threading
from typing import Optional

import jukebox.multitimer as multitimer
import jukebox.publishing as publishing

from ...content_settings import ContentSettingsStore
from . import uri_utils
from .engine import EngineState, SpotifyEngine, SpotifyEngineError
from .resume import RESUMABLE_TYPES, ResumeStore, is_finished
from .web_api import SpotifyWebApi

logger = logging.getLogger('jb.spotify')

PROVIDER = 'spotify'

#: Spotify URI types with a shuffle setting (Liked Songs are 'collection')
SHUFFLE_TYPES = ('album', 'playlist', 'artist', 'collection')

#: Shuffle defaults per URI type, used when ``player.content_defaults.shuffle`` is not configured
DEFAULT_SHUFFLE = {'album': False, 'playlist': True, 'artist': True, 'collection': True}


def map_status(state: Optional[EngineState]) -> dict:
    """Map an engine state to the shared ``playerstatus`` shape.

    The keys mirror the subset of the MPD status the Web App and other components
    consume (``state``, ``songid``, ``title``, ``elapsed`` in seconds, ...).

    :param state: State from :meth:`SpotifyEngine.status`, or None without a Spotify session
    """
    status = {
        'state': 'stop',
        'random': '0',
        'repeat': '0',
        'single': '0',
        'provider': PROVIDER,
    }
    if state is None:
        return status

    status['state'] = state.state
    status['random'] = '1' if state.shuffle else '0'
    status['repeat'] = '1' if (state.repeat_context or state.repeat_track) else '0'
    status['single'] = '1' if state.repeat_track else '0'

    if state.context_uri:
        status['context_uri'] = state.context_uri

    track = state.track
    if track is not None and state.state != 'stop':
        status.update({
            'songid': track.uri,
            'file': track.uri,
            'title': track.name,
            'artist': ', '.join(track.artists),
            'album': track.album,
            'cover_url': track.cover_url,
            'elapsed': f"{track.position_ms / 1000:.3f}",
            'duration': f"{track.duration_ms / 1000:.3f}",
        })
    return status


def _same_uri(uri: str, candidate: Optional[str]) -> bool:
    """Return whether ``candidate`` (as reported by the engine) is the normalized ``uri``."""
    if not candidate:
        return False
    try:
        return uri_utils.normalize_uri(candidate) == uri
    except ValueError:
        return False


class SpotifyBackend:
    """Player backend for Spotify playback through a Spotify Connect engine.

    :param engine: Playback engine, e.g. :class:`go_librespot_engine.GoLibrespotEngine`
    :param web_api: Spotify Web API wrapper for library browsing and cover art
    :param poll_interval: Status poll interval in seconds
    :param resume_store: Resume positions of podcasts and audiobooks (kept in memory if None)
    :param content_settings: Playback settings per album or playlist (kept in memory if None)
    :param shuffle_defaults: Shuffle mode per URI type (``album``, ``playlist``, ...) for content
        without a setting of its own; a missing type leaves shuffle unchanged.
        Defaults to :data:`DEFAULT_SHUFFLE`.
    """

    def __init__(self, engine: SpotifyEngine, web_api: SpotifyWebApi = None, poll_interval: float = 0.25,
                 resume_store: ResumeStore = None, content_settings: ContentSettingsStore = None,
                 shuffle_defaults: Optional[dict] = None, second_swipe_action: Optional[str] = None):
        self.engine = engine
        self.web_api = web_api
        self.poll_interval = poll_interval
        self.resume_store = resume_store or ResumeStore()
        self.content_settings = content_settings or ContentSettingsStore()
        self.shuffle_defaults = dict(DEFAULT_SHUFFLE if shuffle_defaults is None else shuffle_defaults)
        #: Run when the card of the content that is still loaded is swiped again, see :meth:`is_second_swipe`
        self.second_swipe_action = {
            'toggle': self.toggle,
            'play': self.play,
            'skip': self.next,
            'rewind': self.rewind,
            'replay': self.replay,
            'replay_if_stopped': self.replay_if_stopped,
        }.get(second_swipe_action)
        #: Called without arguments when Spotify Connect playback starts while the
        #: backend is inactive. The plugin sets this to select the backend.
        self.on_external_playback = None
        #: Called without arguments when the engine connection or pairing changes.
        #: The plugin sets this to publish the account status.
        self.on_session_change = None
        self.last_played_uri = None
        #: Context the engine reports for the Liked Songs played last (a playlist, not the collection URI)
        self._collection_context = None
        self.connected = False
        #: Engine connection and pairing, see :meth:`session`
        self._session = self._read_session()
        self._active = False
        self._was_playing = False
        self._status = map_status(None)
        self._status_lock = threading.Lock()
        self.status_thread = None
        #: Podcast, audiobook or episode URI whose position is tracked, or None
        self._resume_uri = None
        #: Changes around every load, so status read before a load is not tracked
        self._load_generation = 0
        self._closing = False

    def start(self):
        """Start the engine and poll it for status."""
        self.engine.start()
        self.status_thread = multitimer.GenericEndlessTimerClass('spotify.timer_status',
                                                                 self.poll_interval, self._status_poll)
        self.status_thread.start()

    def exit(self):
        logger.debug("Exit routine of Spotify backend started")
        self._closing = True
        self.resume_store.save(force=True)
        if self.status_thread is None:
            return None
        self.status_thread.close()
        try:
            self.engine.close()
        except Exception as e:
            logger.warning(f"Could not close the Spotify engine: {e}")
        return self.status_thread.timer_thread

    def set_active(self, active):
        self._active = active
        if active:
            publishing.get_publisher().send('playerstatus', self.playerstatus())
        else:
            self._stop_tracking()

    # -- status -------------------------------------------------------------
    def _status_poll(self):
        """Poll the engine and publish the mapped status while active."""
        load_generation = self._load_generation
        # A backend switch during the status request must not look like Connect playback
        was_active = self._active
        try:
            state = self.engine.status()
            self.connected = True
        except SpotifyEngineError as e:
            if self.connected:
                logger.warning(f"Lost connection to {self.engine.player_type()}: {e}")
            state = None
            self.connected = False
        self._check_session()

        status = map_status(state)
        playing = status['state'] == 'play'
        # The coordinator activates the backend before it loads content, so playback
        # that starts while the backend is inactive was started from a Spotify app
        # through Spotify Connect
        started_externally = playing and not self._was_playing and not was_active and not self._active
        self._was_playing = playing
        with self._status_lock:
            self._status = status
        if state is not None and load_generation == self._load_generation:
            self._track_resume(state)

        if started_externally and self.on_external_playback is not None:
            logger.info("Spotify Connect playback started from another device")
            # The other device plays its own content, not what the box was tracking
            self._stop_tracking()
            # Select the backend on its own thread: the coordinator lock may be held by a
            # call that waits for this poll, e.g. exit() closing the poll timer
            threading.Thread(target=self._select_for_external_playback, name='spotify.connect',
                             daemon=True).start()
        elif self._active:
            publishing.get_publisher().send('playerstatus', status)

    def _read_session(self) -> dict:
        try:
            session = dict(self.engine.session())
        except Exception as e:
            logger.debug(f"Could not read the Spotify engine session: {e}")
            session = {'paired': None, 'device_name': None}
        session['connected'] = self.connected
        return session

    def _check_session(self):
        session = self._read_session()
        if session == self._session:
            return
        self._session = session
        if session.get('paired') is not None:
            logger.info(f"Spotify engine {'connected' if session['connected'] else 'disconnected'}, "
                        f"{'paired' if session['paired'] else 'not paired'}")
        if self.on_session_change is not None:
            try:
                self.on_session_change()
            except Exception as e:
                logger.warning(f"Could not publish the Spotify session change: {e}")

    def session(self) -> dict:
        """Return the engine session: ``connected``, ``paired`` (None if unknown) and ``device_name``."""
        return dict(self._session)

    def _select_for_external_playback(self):
        if not self._closing:
            self.on_external_playback()

    def _track_resume(self, state: EngineState):
        """Remember the episode and position of the podcast or audiobook playing."""
        content_uri = self._resume_uri
        if content_uri is None:
            return
        track = state.track
        if state.state == 'stop' or track is None:
            # Playback ended: a show or episode that was heard to the end starts over next time
            entry = self.resume_store.get(content_uri)
            if entry and is_finished(entry):
                self.resume_store.remove(content_uri)
            self.resume_store.save(force=True)
            return
        if not (track.uri or '').startswith('spotify:episode:'):
            return
        self.resume_store.update(content_uri, track.uri, track.position_ms, track.duration_ms)
        self.resume_store.save(force=state.state == 'pause')

    def _stop_tracking(self):
        self._resume_uri = None
        self.resume_store.save(force=True)

    def playerstatus(self):
        with self._status_lock:
            return dict(self._status)

    def get_current_song(self, param):
        return self.playerstatus()

    def get_player_type_and_version(self):
        return self.engine.player_type()

    # -- transport ----------------------------------------------------------
    def play(self):
        self.engine.resume()

    def resume(self):
        self.engine.resume()

    def stop(self):
        # Never raise: the coordinator stops the active backend before switching,
        # which must succeed even if the engine is not running
        try:
            self.engine.stop()
        except SpotifyEngineError as e:
            logger.warning(f"Could not stop Spotify playback: {e}")
        finally:
            self.resume_store.save(force=True)

    def pause(self, state: int = 1):
        """Enforce pause to state (1: pause, 0: resume)"""
        if state:
            self.engine.pause()
        else:
            self.engine.resume()

    def toggle(self):
        self.engine.toggle()

    def prev(self):
        self.engine.prev()

    def next(self):
        self.engine.next()

    def seek(self, new_time):
        """Seek to an absolute position in seconds (the unit shared with the MPD backend)"""
        self.engine.seek(round(float(new_time) * 1000))

    def seek_relative(self, seconds):
        """Seek forwards (positive) or backwards (negative) by seconds, staying within the current track"""
        state = self.engine.status()
        track = state.track if state is not None else None
        position = (track.position_ms if track else 0) + round(float(seconds) * 1000)
        duration = track.duration_ms if track else 0
        if duration:
            position = min(position, duration)
        self.engine.seek(max(0, position))

    def replay(self):
        """Play the last played Spotify content from the beginning"""
        if self.last_played_uri is None:
            logger.info("Nothing to replay: no Spotify content played yet")
            return
        self.resume_store.remove(self.last_played_uri)
        self._play_uri(self.last_played_uri)

    def rewind(self):
        self.replay()

    def replay_if_stopped(self):
        if self.playerstatus()['state'] == 'stop':
            self.replay()

    def shuffle(self, option='toggle'):
        if option == 'toggle':
            self.engine.set_shuffle(self.playerstatus()['random'] == '0')
        elif option == 'enable':
            self.engine.set_shuffle(True)
        elif option == 'disable':
            self.engine.set_shuffle(False)
        else:
            logger.error(f"'{option}' does not exist for 'shuffle'")

    def _repeatmode(self, mode):
        self.engine.set_repeat(context=mode == 'repeat', track=mode == 'single')

    def repeat(self, option='toggle'):
        status = self.playerstatus()
        if option == 'toggle':
            if status['repeat'] == '0':
                self._repeatmode('repeat')
            elif status['single'] == '0':
                self._repeatmode('single')
            else:
                self._repeatmode(None)
        elif option == 'toggle_repeat':
            self._repeatmode('repeat' if status['repeat'] == '0' else None)
        elif option == 'toggle_repeat_single':
            self._repeatmode('single' if status['single'] == '0' else None)
        elif option == 'enable_repeat':
            self._repeatmode('repeat')
        elif option == 'enable_repeat_single':
            self._repeatmode('single')
        elif option == 'disable':
            self._repeatmode(None)
        else:
            logger.error(f"'{option}' does not exist for 'repeat'")

    def get_volume(self):
        return self.engine.get_volume()

    def set_volume(self, volume):
        self.engine.set_volume(int(volume))
        return self.get_volume()

    # -- content settings ---------------------------------------------------
    def _shuffle_default(self, uri_type: str) -> Optional[bool]:
        default = self.shuffle_defaults.get(uri_type)
        return None if default is None else bool(default)

    def _shuffle_for(self, uri: str) -> Optional[bool]:
        """Shuffle mode for playing ``uri``: True, False, or None to leave it as it is.

        The content's own setting wins over the default for its type. Podcasts, audiobooks
        and episodes never shuffle (they resume), single tracks leave the mode unchanged.
        """
        uri_type = uri_utils.parse_uri(uri)[0]
        if uri_type in RESUMABLE_TYPES:
            return False
        if uri_type not in SHUFFLE_TYPES:
            return None
        setting = self.content_settings.get(PROVIDER, uri).get('shuffle')
        if setting is not None:
            return bool(setting)
        return self._shuffle_default(uri_type)

    def get_content_settings(self, content_uri: str) -> dict:
        """Return the playback settings of a Spotify album, playlist, artist or Liked Songs.

        :return: ``{shuffle, defaults: {shuffle}, supported: [...]}``: ``shuffle`` is the content's own
            setting (None: use the default), ``defaults`` the default for its type, ``supported``
            the settings that apply to this type of content
        """
        uri = uri_utils.normalize_uri(content_uri)
        uri_type = uri_utils.parse_uri(uri)[0]
        supported = uri_type in SHUFFLE_TYPES
        return {
            'shuffle': self.content_settings.get(PROVIDER, uri).get('shuffle') if supported else None,
            'defaults': {'shuffle': self._shuffle_default(uri_type) if supported else None},
            'supported': ['shuffle'] if supported else [],
        }

    def set_content_settings(self, content_uri: str, shuffle: Optional[bool] = None) -> dict:
        """Set the playback settings of a Spotify album, playlist, artist or Liked Songs.

        :param shuffle: True or False, or None to use the default for the content type
        :return: The settings as :meth:`get_content_settings` returns them
        """
        uri = uri_utils.normalize_uri(content_uri)
        uri_type = uri_utils.parse_uri(uri)[0]
        if uri_type not in SHUFFLE_TYPES:
            raise ValueError(f"Spotify {uri_type} content has no shuffle setting")
        self.content_settings.update(PROVIDER, uri, shuffle=None if shuffle is None else bool(shuffle))
        logger.info(f"Shuffle of '{uri}' set to {'default' if shuffle is None else bool(shuffle)}")
        return self.get_content_settings(uri)

    # -- content ------------------------------------------------------------
    def _play_uri(self, uri: str):
        normalized = uri_utils.normalize_uri(uri)
        resumable = uri_utils.parse_uri(normalized)[0] in RESUMABLE_TYPES
        shuffle = self._shuffle_for(normalized)
        # Status read during the load belongs to the previous content
        self._load_generation += 1
        if self._resume_uri is not None:
            self._stop_tracking()
        entry = self.resume_store.get(normalized) if resumable else None
        if entry:
            self._resume(normalized, entry, shuffle)
        else:
            logger.info(f"Play Spotify content: '{normalized}'"
                        + ('' if shuffle is None else f" (shuffle {'on' if shuffle else 'off'})"))
            self.engine.load(normalized, shuffle=shuffle)
        self._collection_context = self._loaded_context() if uri_utils.parse_uri(normalized)[0] == 'collection' else None
        self.last_played_uri = normalized
        self._resume_uri = normalized if resumable else None
        self._load_generation += 1

    def _loaded_context(self) -> Optional[str]:
        try:
            state = self.engine.status()
        except SpotifyEngineError:
            return None
        return state.context_uri if state is not None else None

    def _resume(self, uri: str, entry: dict, shuffle: Optional[bool] = None):
        """Continue a podcast, audiobook or episode at its saved position."""
        skip_to_uri = entry['episode'] if entry['episode'] != uri else None
        logger.info(f"Resume Spotify content '{uri}' at {entry['position_ms'] / 1000:.0f} s of '{entry['episode']}'")
        try:
            self.engine.load(uri, position_ms=entry['position_ms'], skip_to_uri=skip_to_uri, shuffle=shuffle)
        except SpotifyEngineError as e:
            # e.g. the saved episode is no longer part of the show
            logger.warning(f"Could not resume '{uri}', playing from the beginning: {e}")
            self.resume_store.remove(uri)
            self.engine.load(uri, shuffle=shuffle)

    def is_second_swipe_of(self, content_uri: str) -> bool:
        """Return whether a card for ``content_uri`` should run the second-swipe action.

        True if a second-swipe action is configured and the content is still what Spotify plays
        or has paused: started from the box last, and not replaced by Spotify Connect playback.
        """
        if self.second_swipe_action is None or self.last_played_uri is None:
            return False
        try:
            uri = uri_utils.normalize_uri(content_uri)
            state = self.engine.status()
        except (ValueError, SpotifyEngineError):
            return False
        if uri != self.last_played_uri or state is None or state.state not in ('play', 'pause'):
            return False
        if self._collection_context is not None and state.context_uri == self._collection_context:
            return True
        loaded = [state.context_uri, state.track.uri if state.track else None]
        return any(_same_uri(uri, candidate) for candidate in loaded)

    def play_second_swipe(self):
        """Run the configured second-swipe action, e.g. resume the paused content."""
        logger.info("Second swipe of the loaded Spotify content")
        self.second_swipe_action()

    def play_single(self, song_url):
        """Play a Spotify track (or any other Spotify URI / share link)"""
        self._play_uri(song_url)

    def play_album(self, albumartist: str, album: str, content_uri=None):
        """Play a Spotify album or playlist identified by ``content_uri``"""
        if not content_uri:
            raise ValueError(f"Spotify album '{album}' by '{albumartist}' has no content URI")
        self._play_uri(content_uri)

    def get_single_coverart(self, song_url):
        if self.web_api is None:
            return None
        return self.web_api.get_metadata(song_url).get('cover_url')

    def get_album_coverart(self, albumartist: str, album: str, content_uri=None):
        if self.web_api is None or not content_uri:
            return None
        return self.web_api.get_metadata(content_uri).get('cover_url')

    # -- library ------------------------------------------------------------
    def library_source(self):
        return {
            'id': PROVIDER,
            'label': 'Spotify',
            'views': [
                {
                    'id': 'playlists',
                    'label': 'Playlists',
                    'kind': 'items',
                    'content_types': ['playlist'],
                },
                {
                    'id': 'albums',
                    'label': 'Albums',
                    'kind': 'items',
                    'content_types': ['album'],
                },
                {
                    'id': 'songs',
                    'label': 'Songs',
                    'kind': 'songs',
                    'content_types': [],
                },
                {
                    'id': 'podcasts',
                    'label': 'Podcasts',
                    'kind': 'items',
                    'content_types': ['podcast'],
                },
                {
                    'id': 'audiobooks',
                    'label': 'Audiobooks',
                    'kind': 'items',
                    'content_types': ['audiobook'],
                },
            ],
        }

    def list_library_items(self, content_types=None):
        if self.web_api is None:
            return []
        listings = {
            'playlist': self.web_api.list_playlists,
            'album': self.web_api.list_saved_albums,
            'podcast': self.web_api.list_saved_podcasts,
            'audiobook': self.web_api.list_saved_audiobooks,
        }
        items = []
        for content_type, listing in listings.items():
            if content_types is None or content_type in content_types:
                items.extend(listing())
        return items

    def list_library_songs(self):
        if self.web_api is None:
            return []
        return self.web_api.list_saved_tracks()

    def list_albums(self):
        return self.list_library_items()

    def list_songs_by_artist_and_album(self, albumartist, album, content_uri=None):
        if self.web_api is None or not content_uri:
            return []
        return self.web_api.list_tracks(content_uri)

    def get_song_by_url(self, song_url):
        if self.web_api is None:
            return []
        song = self.web_api.get_song(song_url)
        return [song] if song else []
