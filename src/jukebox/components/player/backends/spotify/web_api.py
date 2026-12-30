# RPi-Jukebox-RFID Version 3
# Copyright (c) See file LICENSE in project root folder
"""Spotify Web API client for library browsing, search and cover art.

This is a *separate* concern from playback (go-librespot). It uses **spotipy**
with **Authorization Code + PKCE** (``spotipy.oauth2.SpotifyPKCE``) and a
``http://127.0.0.1:<port>/callback`` redirect (IP, NOT ``localhost`` -- required
since Spotify's 27 Nov 2025 OAuth migration). PKCE needs only the app's
``client_id``; no client secret is stored.

The token cache is persisted to a file under ``shared/settings/`` so the box
re-authenticates only once. spotipy handles token refresh transparently.

Only endpoints available to Development Mode apps after Spotify's February 2026
changes are used: ``/me``, ``/me/playlists``, ``/me/albums``, ``/me/tracks``,
``/me/shows``, ``/me/audiobooks``, ``/albums/{id}``, ``/playlists/{id}``,
``/playlists/{id}/items``, ``/shows/{id}``, ``/tracks/{id}``, ``/episodes/{id}``
and ``/search``.
Note that playlist contents are only returned for playlists the user owns or
collaborates on; other playlists can still be played and assigned to cards.
Playlist items and search results therefore carry ``tracks_available``.
"""
import logging
import time

from . import uri_utils

logger = logging.getLogger('jb.spotify.webapi')

#: OAuth scopes: read access to the user's playlists and library (albums, songs, podcasts, audiobooks).
#: ``user-read-private`` lets requests use ``market='from_token'`` (search, shows, episodes):
#: without it Spotify answers them with 403 "Insufficient client scope".
SCOPE = 'playlist-read-private playlist-read-collaborative user-library-read user-read-private'

#: Spotify caps the search 'limit' at 10 for Development Mode apps
MAX_SEARCH_LIMIT = 10

#: Page size for library and track listings (Spotify maximum)
_PAGE_SIZE = 50

#: Upper bound of entries fetched for a single listing, to keep the Web App responsive
_MAX_ENTRIES = 500

#: Seconds library and track listings are cached. Listings take several requests and
#: the player coordinator serializes catalog calls with playback commands.
LISTING_TTL = 300

PROVIDER = 'spotify'

#: Cover Spotify's own clients show for Liked Songs
LIKED_SONGS_COVER = 'https://misc.scdn.co/liked-songs/liked-songs-300.png'


class SpotifyWebApi:
    """Wrapper around spotipy providing Web App friendly results.

    Degrades gracefully: if spotipy is not installed, no client id is configured
    or the user has not authorized the app yet, the methods return empty results
    instead of raising.

    :param client_id: Spotify application client id
    :param redirect_port: Local port for the OAuth redirect listener
    :param cache_path: File path for the persisted token cache
    """

    def __init__(self, client_id: str = None, redirect_port: int = 8080, cache_path: str = None):
        self.client_id = client_id
        self.redirect_port = redirect_port
        self.redirect_uri = f'http://127.0.0.1:{redirect_port}/callback'
        self.cache_path = cache_path
        self._auth_manager = None
        self._client = None
        # Per-URI metadata cache (Spotify object metadata is immutable), so the
        # card list / repeated cover lookups don't re-hit the Web API every render.
        self._metadata_cache = {}
        self._listing_cache = {}
        self._user = None
        self.set_client_id(client_id)

    def set_client_id(self, client_id: str):
        """(Re)build the spotipy client and auth manager for ``client_id``."""
        self.client_id = client_id
        self._auth_manager = None
        self._client = None
        self._listing_cache = {}
        self._user = None
        if not client_id:
            logger.warning("Spotify Web API disabled: client_id not configured")
            return
        try:
            import spotipy
            from spotipy.oauth2 import SpotifyPKCE
        except ImportError:
            logger.warning("Spotify Web API disabled: 'spotipy' is not installed")
            return

        self._auth_manager = SpotifyPKCE(
            client_id=client_id,
            redirect_uri=self.redirect_uri,
            scope=SCOPE,
            cache_path=self.cache_path,
            open_browser=False,
        )
        self._client = spotipy.Spotify(auth_manager=self._auth_manager)

    # -- connection state ---------------------------------------------------
    def is_connected(self) -> bool:
        """Return True if a (cached) token with the required scopes is available."""
        if self._auth_manager is None:
            return False
        try:
            token = self._auth_manager.get_cached_token()
        except Exception as e:
            logger.debug(f"Could not read cached Spotify token: {e}")
            return False
        return token is not None

    # -- one-time auth flow -------------------------------------------------
    def start_auth(self) -> dict:
        """Begin the PKCE auth flow and return the URL the user must open.

        :return: ``{'auth_url': str}`` (empty string if unavailable)
        """
        if self._auth_manager is None:
            logger.warning("Cannot start Spotify auth: Web API not configured")
            return {'auth_url': ''}
        return {'auth_url': self._auth_manager.get_authorize_url()}

    def complete_auth(self, code_or_url: str) -> dict:
        """Complete the PKCE auth flow with the redirect code or full URL.

        :param code_or_url: The ``code`` query param OR the full redirect URL
        :return: ``{'success': bool}``
        """
        if self._auth_manager is None:
            return {'success': False}
        try:
            code = code_or_url
            if '://' in code_or_url or 'code=' in code_or_url:
                code = self._auth_manager.parse_response_code(code_or_url)
            # Exchange the new code even if a token is cached: the cached one may be
            # revoked, belong to another account or lack scopes
            self._auth_manager.get_access_token(code, check_cache=False)
        except Exception as e:
            logger.error(f"Spotify auth completion failed: {e}")
            return {'success': False}
        self._listing_cache = {}
        self._user = None
        return {'success': True}

    def _ready(self, purpose: str) -> bool:
        if self._client is None or not self.is_connected():
            logger.info(f"Spotify {purpose} unavailable: Web API not configured or not authorized")
            return False
        return True

    def _current_user(self) -> dict:
        """Return the authorized user's profile, or ``{}`` if it cannot be read."""
        if self._user is None:
            try:
                self._user = self._client.current_user() or {}
            except Exception as e:
                logger.warning(f"Could not read the Spotify user: {e}")
                return {}
        return self._user

    def _current_user_id(self):
        """Return the authorized user's id, or None if it cannot be determined."""
        return self._current_user().get('id')

    # -- library ------------------------------------------------------------
    def _cached(self, key: str, fetch):
        """Return the cached listing for ``key``, calling ``fetch`` when missing or expired."""
        now = time.monotonic()
        cached = self._listing_cache.get(key)
        if cached is not None and cached[0] > now:
            return cached[1]
        value = fetch()
        self._listing_cache[key] = (now + LISTING_TTL, value)
        return value

    def _collect(self, first_page: dict) -> list:
        """Follow spotipy paging objects until exhausted or ``_MAX_ENTRIES`` is reached."""
        items = []
        page = first_page
        while page:
            items.extend(entry for entry in (page.get('items') or []) if entry)
            if len(items) >= _MAX_ENTRIES or not page.get('next'):
                break
            page = self._client.next(page)
        return items[:_MAX_ENTRIES]

    def list_playlists(self) -> list:
        """Return the user's playlists as library items."""
        if not self._ready('playlists'):
            return []
        return self._cached('playlists', self._fetch_playlists)

    def _fetch_playlists(self) -> list:
        user = self._current_user()
        playlists = [shape_playlist_item(entry, user.get('id'))
                     for entry in self._collect(self._client.current_user_playlists(limit=_PAGE_SIZE))]
        # Liked Songs come first, as in Spotify's own clients
        return ([shape_liked_songs_item(user)] if user.get('id') else []) + playlists

    def list_saved_albums(self) -> list:
        """Return the user's saved albums as library items."""
        if not self._ready('saved albums'):
            return []
        return self._cached('albums', lambda: [
            shape_album_item(entry['album'])
            for entry in self._collect(self._client.current_user_saved_albums(limit=_PAGE_SIZE))
            if entry.get('album')
        ])

    def list_saved_tracks(self) -> list:
        """Return the user's Liked Songs as song entries."""
        if not self._ready('saved tracks'):
            return []
        return self._cached('songs', lambda: [
            shape_song(entry['track'])
            for entry in self._collect(self._client.current_user_saved_tracks(limit=_PAGE_SIZE))
            if entry.get('track')
        ])

    def list_saved_podcasts(self) -> list:
        """Return the user's saved podcasts as library items."""
        if not self._ready('saved podcasts'):
            return []
        return self._cached('podcasts', self._fetch_podcasts)

    def _fetch_podcasts(self) -> list:
        # Spotify also lists the saved audiobooks among the saved shows
        audiobooks = {item['content_uri'] for item in self.list_saved_audiobooks()}
        return [shape_podcast_item(entry['show'])
                for entry in self._collect(self._client.current_user_saved_shows(limit=_PAGE_SIZE))
                if entry.get('show') and entry['show'].get('uri') not in audiobooks]

    def list_saved_audiobooks(self) -> list:
        """Return the user's saved audiobooks as library items."""
        if not self._ready('saved audiobooks'):
            return []
        # spotipy has no call for the saved audiobooks
        return self._cached('audiobooks', lambda: [
            shape_audiobook_item(entry)
            for entry in self._collect(self._client._get('me/audiobooks', limit=_PAGE_SIZE))
        ])

    def list_tracks(self, content_uri: str) -> list:
        """Return the tracks of an album or playlist, or the episodes of a show, as song entries.

        :param content_uri: Spotify album, playlist, podcast or audiobook URI / share link
        """
        if not self._ready('track listing'):
            return []
        content_type, content_id = uri_utils.parse_uri(content_uri)
        if content_type == 'collection':
            return self.list_saved_tracks()
        if content_type == 'artist':
            # Spotify refuses an artist's top tracks to Development Mode apps (403)
            return []
        if content_type not in ('album', 'playlist', 'show'):
            raise ValueError(f"Cannot list tracks of Spotify {content_type} '{content_uri}'")
        if content_type == 'playlist' and self._is_known_unshared(content_id):
            return []
        return self._cached(f'tracks:{content_type}:{content_id}',
                            lambda: self._fetch_tracks(content_type, content_id))

    def _is_known_unshared(self, playlist_id: str) -> bool:
        """Return True if the cached playlist listing marks the playlist's tracks as unavailable."""
        cached = self._listing_cache.get('playlists')
        playlists = cached[1] if cached else []
        return any(not item['tracks_available'] and uri_utils.parse_uri(item['content_uri'])[1] == playlist_id
                   for item in playlists)

    def _fetch_tracks(self, content_type: str, content_id: str) -> list:
        if content_type == 'album':
            album = self._client.album(content_id)
            tracks = self._collect(album.get('tracks'))
            return [shape_song(track, album) for track in tracks]
        if content_type == 'show':
            # Audiobooks are shows too; their chapters are listed as episodes
            show = self._client.show(content_id, market='from_token')
            return [shape_episode(episode, show) for episode in self._collect(show.get('episodes'))]
        try:
            entries = self._collect(self._client.playlist_items(content_id, additional_types=('track',)))
        except Exception as e:
            if getattr(e, 'http_status', None) not in (403, 404):
                raise
            # Development Mode apps only get the contents of playlists the user owns or collaborates on:
            # others answer 403, Spotify's own playlists (e.g. "This Is ...") 404
            logger.info(f"Spotify does not share the tracks of playlist '{content_id}'")
            return []
        # Since February 2026 playlist entries carry the track as 'item' (previously 'track')
        tracks = (entry.get('item') or entry.get('track') for entry in entries)
        return [shape_song(track) for track in tracks if track and track.get('type', 'track') == 'track']

    def get_song(self, uri: str) -> dict:
        """Return a Spotify URI as song entry, or ``{}`` if unavailable.

        Tracks and episodes are looked up in full. Other content (e.g. an album on a
        ``play_single`` card migrated from the former ``play_spotify`` alias) gets its
        name and cover.
        """
        if not self._ready('track lookup'):
            return {}
        try:
            uri_type, uri_id = uri_utils.parse_uri(uri)
            if uri_type == 'track':
                return shape_song(self._client.track(uri_id))
            if uri_type == 'episode':
                return shape_episode(self._client.episode(uri_id, market='from_token'))
        except Exception as e:
            logger.error(f"Spotify song lookup failed for {uri}: {e}")
            return {}
        metadata = self.get_metadata(uri)
        if not metadata:
            return {}
        return {
            'provider': PROVIDER,
            'file': uri,
            'title': metadata.get('name'),
            'artist': ', '.join(metadata.get('artists') or []),
            'album': metadata.get('album'),
            'cover_url': metadata.get('cover_url'),
        }

    # -- search & metadata --------------------------------------------------
    def search(self, query: str, types: str = 'track,album,playlist', limit: int = MAX_SEARCH_LIMIT) -> list:
        """Search Spotify, returning a flat list of Web App friendly items.

        :param query: Free-text search query
        :param types: Comma-separated Spotify object types (track, album, artist, playlist, show, audiobook)
        :param limit: Max items per type (clamped to ``MAX_SEARCH_LIMIT``)
        :return: list of dicts ``{uri, type, name, artists, album, cover_url, duration_ms}``
        """
        if not self._ready('search'):
            return []
        limit = max(1, min(int(limit), MAX_SEARCH_LIMIT))
        try:
            # Audiobooks are only returned for a market
            raw = self._client.search(q=query, type=types, limit=limit, market='from_token')
        except Exception as e:
            logger.error(f"Spotify search failed: {e}")
            return []
        return flatten_search(raw, self._current_user_id())

    def get_metadata(self, uri: str) -> dict:
        """Return normalized metadata for a single Spotify URI.

        :param uri: A Spotify URI or share link
        :return: dict ``{uri, type, name, artists, album, cover_url, duration_ms}``
            or ``{}`` on error
        """
        if not self._ready('metadata'):
            return {}
        try:
            uri_type, uri_id = uri_utils.parse_uri(uri)
        except ValueError as e:
            logger.error(f"get_metadata: {e}")
            return {}
        if uri_type == 'collection':
            return shape_search_liked_songs(uri)
        cache_key = f"{uri_type}:{uri_id}"
        cached = self._metadata_cache.get(cache_key)
        if cached is not None:
            return cached
        fetchers = {
            'track': lambda: shape_search_track(self._client.track(uri_id)),
            'album': lambda: shape_search_album(self._client.album(uri_id)),
            'playlist': lambda: shape_search_playlist(self._client.playlist(uri_id, fields='uri,name,owner,images')),
            'artist': lambda: shape_search_artist(self._client.artist(uri_id)),
            'show': lambda: shape_search_show(self._client.show(uri_id, market='from_token')),
            'episode': lambda: shape_search_episode(self._client.episode(uri_id, market='from_token')),
        }
        if uri_type not in fetchers:
            logger.warning(f"get_metadata: unsupported type '{uri_type}'")
            return {}
        try:
            result = fetchers[uri_type]()
        except Exception as e:
            logger.error(f"Spotify get_metadata failed for {uri}: {e}")
            return {}
        self._metadata_cache[cache_key] = result
        return result


# -- result shaping helpers (module level, pure -> easy to unit test) -------
def first_image_url(images):
    """Return the first image URL from a Spotify ``images`` list, or None."""
    if images:
        return images[0].get('url')
    return None


def artist_names(artists):
    """Return a list of artist name strings from a Spotify ``artists`` list."""
    return [a.get('name', '') for a in (artists or [])]


def playlist_tracks_available(item: dict, user_id: str = None) -> bool:
    """Return whether the Web API lists the tracks of a playlist.

    Development Mode apps only get the contents of playlists the user owns or
    collaborates on. Without a known ``user_id`` the tracks are assumed available.
    """
    if user_id is None or item.get('collaborative'):
        return True
    return (item.get('owner') or {}).get('id') == user_id


def shape_playlist_item(item: dict, user_id: str = None) -> dict:
    """Shape a Spotify playlist object into a player library item."""
    owner = item.get('owner') or {}
    return {
        'provider': PROVIDER,
        'content_type': 'playlist',
        'content_uri': item.get('uri'),
        'albumartist': owner.get('display_name') or owner.get('id'),
        'album': item.get('name'),
        'cover_url': first_image_url(item.get('images')),
        'tracks_available': playlist_tracks_available(item, user_id),
    }


def shape_liked_songs_item(user: dict) -> dict:
    """Shape the user's Liked Songs into a playlist library item."""
    return {
        'provider': PROVIDER,
        'content_type': 'playlist',
        'content_uri': uri_utils.collection_uri(user['id']),
        'albumartist': user.get('display_name') or user['id'],
        'album': 'Liked Songs',
        'cover_url': LIKED_SONGS_COVER,
        'tracks_available': True,
    }


def shape_search_liked_songs(uri: str) -> dict:
    """Return the metadata of a Liked Songs collection URI."""
    return {'uri': uri, 'type': 'collection', 'name': 'Liked Songs', 'artists': [],
            'album': None, 'cover_url': LIKED_SONGS_COVER, 'duration_ms': None}


def shape_podcast_item(show: dict) -> dict:
    """Shape a Spotify show object into a podcast library item."""
    return {
        'provider': PROVIDER,
        'content_type': 'podcast',
        'content_uri': show.get('uri'),
        'albumartist': show_authors(show),
        'album': show.get('name'),
        'cover_url': first_image_url(show.get('images')),
    }


def shape_audiobook_item(audiobook: dict) -> dict:
    """Shape a Spotify audiobook object into a library item. Its URI is a show URI."""
    return {**shape_podcast_item(audiobook), 'content_type': 'audiobook'}


def shape_album_item(item: dict) -> dict:
    """Shape a Spotify album object into a player library item."""
    return {
        'provider': PROVIDER,
        'content_type': 'album',
        'content_uri': item.get('uri'),
        'albumartist': ', '.join(artist_names(item.get('artists'))),
        'album': item.get('name'),
        'cover_url': first_image_url(item.get('images')),
    }


def shape_song(track: dict, album: dict = None) -> dict:
    """Shape a Spotify track object into a player song entry.

    :param track: Spotify track object
    :param album: Album object for album track listings, whose tracks carry no album data
    """
    album = album or track.get('album') or {}
    duration_ms = track.get('duration_ms')
    return {
        'provider': PROVIDER,
        'file': track.get('uri'),
        'title': track.get('name'),
        'artist': ', '.join(artist_names(track.get('artists'))),
        'album': album.get('name'),
        'albumartist': ', '.join(artist_names(album.get('artists'))),
        'track': track.get('track_number'),
        'duration': duration_ms / 1000 if duration_ms is not None else None,
        'cover_url': first_image_url(album.get('images')),
    }


def show_authors(show: dict) -> str:
    """Return the authors of an audiobook or the publisher of a podcast, or None."""
    authors = ', '.join(author.get('name') for author in show.get('authors') or [] if author.get('name'))
    return authors or show.get('publisher') or None


def shape_episode(episode: dict, show: dict = None) -> dict:
    """Shape a Spotify episode or audiobook chapter into a player song entry.

    :param episode: Spotify episode object
    :param show: Show object for show listings, whose episodes carry no show data
    """
    show = show or episode.get('show') or {}
    duration_ms = episode.get('duration_ms')
    return {
        'provider': PROVIDER,
        'file': episode.get('uri'),
        'title': episode.get('name'),
        'artist': show.get('name'),
        'album': show.get('name'),
        'albumartist': show_authors(show),
        'track': None,
        'duration': duration_ms / 1000 if duration_ms is not None else None,
        'cover_url': first_image_url(episode.get('images')) or first_image_url(show.get('images')),
    }


def shape_search_track(item: dict) -> dict:
    """Shape a Spotify track object into a search result."""
    album = item.get('album') or {}
    return {
        'uri': item.get('uri'),
        'type': 'track',
        'name': item.get('name'),
        'artists': artist_names(item.get('artists')),
        'album': album.get('name'),
        'cover_url': first_image_url(album.get('images')),
        'duration_ms': item.get('duration_ms'),
    }


def shape_search_album(item: dict) -> dict:
    """Shape a Spotify album object into a search result."""
    return {
        'uri': item.get('uri'),
        'type': 'album',
        'name': item.get('name'),
        'artists': artist_names(item.get('artists')),
        'album': item.get('name'),
        'cover_url': first_image_url(item.get('images')),
        'duration_ms': None,
    }


def shape_search_artist(item: dict) -> dict:
    """Shape a Spotify artist object into a search result.

    An artist plays as a context of its own, like an album. Its tracks cannot be listed:
    Spotify refuses an artist's top tracks to Development Mode apps.
    """
    return {
        'uri': item.get('uri'),
        'type': 'artist',
        'name': item.get('name'),
        'artists': [item['name']] if item.get('name') else [],
        'album': None,
        'cover_url': first_image_url(item.get('images')),
        'duration_ms': None,
        'tracks_available': False,
    }


def shape_search_playlist(item: dict, user_id: str = None) -> dict:
    """Shape a Spotify playlist object into a search result."""
    owner = item.get('owner') or {}
    return {
        'uri': item.get('uri'),
        'type': 'playlist',
        'name': item.get('name'),
        'artists': [owner.get('display_name')] if owner.get('display_name') else [],
        'album': None,
        'cover_url': first_image_url(item.get('images')),
        'duration_ms': None,
        'tracks_available': playlist_tracks_available(item, user_id),
    }


def shape_search_show(item: dict) -> dict:
    """Shape a Spotify show (podcast) object into a search result."""
    return {
        'uri': item.get('uri'),
        'type': 'show',
        'name': item.get('name'),
        'artists': [show_authors(item)] if show_authors(item) else [],
        'album': None,
        'cover_url': first_image_url(item.get('images')),
        'duration_ms': None,
    }


def shape_search_audiobook(item: dict) -> dict:
    """Shape a Spotify audiobook object into a search result. Its URI is a show URI."""
    return {**shape_search_show(item), 'type': 'audiobook'}


def shape_search_episode(item: dict) -> dict:
    """Shape a Spotify episode object into a search result."""
    show = item.get('show') or {}
    return {
        'uri': item.get('uri'),
        'type': 'episode',
        'name': item.get('name'),
        'artists': [show['name']] if show.get('name') else [],
        'album': show.get('name'),
        'cover_url': first_image_url(item.get('images')) or first_image_url(show.get('images')),
        'duration_ms': item.get('duration_ms'),
    }


def flatten_search(raw: dict, user_id: str = None) -> list:
    """Flatten a spotipy search response into a single ordered list of items.

    spotipy returns one keyed section per requested type, each with an
    ``items`` list (some entries may be ``None``).

    :param user_id: Id of the authorized user, to tell which playlists list their tracks
    """
    shapers = {
        'tracks': shape_search_track,
        'albums': shape_search_album,
        'artists': shape_search_artist,
        'playlists': lambda item: shape_search_playlist(item, user_id),
        'shows': shape_search_show,
        'audiobooks': shape_search_audiobook,
        'episodes': shape_search_episode,
    }
    results = []
    for section_key, shaper in shapers.items():
        section = raw.get(section_key) or {}
        for item in section.get('items') or []:
            if item:
                results.append(shaper(item))
    return results
