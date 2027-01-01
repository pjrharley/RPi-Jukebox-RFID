# Spotify Backend

Spotify playback is a [player backend](./player-backends.md) registered with the player
coordinator as `spotify`. It follows the backend contract, so cards, the Web App, timers, GPIO
buttons and all other components keep talking to `player.ctrl` and need no Spotify-specific code.
For end-user setup see the [builder guide](../builders/components/spotify.md).

## Overview

```text
RFID swipe / Web App ──► player.ctrl.play_album(..., content_uri='spotify:album:…', provider='spotify')
                               │
                               ▼  PlayerCoordinator: stops the active backend, selects 'spotify'
                         SpotifyBackend ──► SpotifyEngine (playback)
                               │        │     ├─ SoloistEngine ──► Spotify Soloist WebSocket API
                               │        │     └─ GoLibrespotEngine ──► go-librespot REST API
                               │        └─► Spotify Web API via spotipy (library, cover art)
                               ▼
              publishes 'playerstatus' (provider='spotify') while active
```

The code lives in `src/jukebox/components/player/`:

* `backends/spotify/__init__.py`: `SpotifyBackend` and the status mapping
* `backends/spotify/engine.py`: the engine interface, `EngineState` and `SpotifyEngineError`
* `backends/spotify/soloist_client.py`, `soloist_engine.py`: the Spotify Soloist engine
* `backends/spotify/soloist_service.py`: Soloist API key file, service control, update status
* `backends/spotify/soloist_updater.py`: downloads and refreshes the Soloist binary
  (`src/jukebox/run_update_soloist.py` is its command line)
* `backends/spotify/go_librespot_client.py`, `go_librespot_engine.py`: the go-librespot engine
* `backends/spotify/web_api.py`: Spotify Web API wrapper (spotipy, Authorization Code + PKCE)
* `backends/spotify/uri_utils.py`: normalizes share links to `spotify:<type>:<id>` URIs and
  accepts the Liked Songs collection URI `spotify:user:<user id>:collection`. Audiobook and chapter
  references map to show and episode URIs: Spotify serves audiobooks as shows with the same id.
* `backends/spotify/resume.py`: resume positions of podcasts, audiobooks and episodes
* `spotify_plugin.py`: registers the backend when `spotify.enable` is set, plus the
  `player.spotify` account plugin

## Registration

Both player entry points (`player.plugin` and the `playermpd` compatibility plugin) call
`register_spotify_backend()` after creating the coordinator with MPD. MPD therefore stays the
default backend, so legacy cards and calls without `provider` are unaffected. Registration is
skipped unless `spotify.enable` is true, and errors are logged instead of raised, so a broken
Spotify setup cannot keep MPD from loading.

## Playback Engines

`SpotifyBackend` owns everything that is the same however Spotify is played: resume, Spotify
Connect detection, status mapping, library and Web API. Playback goes through a
`SpotifyEngine` (`engine.py`), selected by `spotify.engine` (`soloist` or `go_librespot`, default
`go_librespot` for existing installations; the setup script selects `soloist`):

| Engine method | Meaning |
| --- | --- |
| `status()` | `EngineState` (`state` `play`/`pause`/`stop`, shuffle, repeat, `context_uri`, `TrackInfo` with positions in ms), or `None` without a Spotify session |
| `load(uri, position_ms=None, skip_to_uri=None, shuffle=None)` | Start a URI, optionally at a track within the context and a position (resume), shuffled (`True`), in order (`False`) or with the shuffle mode unchanged (`None`) |
| `resume`, `pause`, `toggle`, `stop`, `next`, `prev`, `seek(ms)` | Transport |
| `get_volume`, `set_volume` | Engine volume in percent |
| `set_shuffle(enabled)`, `set_repeat(context, track)` | Playback modes |
| `session()` | `{'paired', 'device_name'}` without raising; `paired` is `None` if the engine cannot tell |
| `start`, `close`, `player_type` | Lifecycle and the name reported as player type |

Engines raise `SpotifyEngineError` (or a subclass) for failures. The backend polls `status()`
every `spotify.status_poll_interval` seconds; engines that are event driven answer from a cache.
A new engine needs an `ENGINES` entry in `spotify_plugin.py` and, to be installable, a branch in
`installation/components/setup_spotify.sh`.

## Backend Contract

| Contract | Spotify implementation |
| --- | --- |
| `play_single(song_url)` | Plays the Spotify URI (normally a track); episodes resume |
| `play_album(albumartist, album, content_uri)` | Plays the album, playlist, Liked Songs, podcast or audiobook `content_uri`; shows resume; raises without it |
| Transport, `seek(seconds)` | The engine; seek is converted to milliseconds in the backend |
| `shuffle`, `repeat` | Same options and toggle cycle as MPD, mapped to shuffle/repeat context/track |
| `playerstatus()` | MPD-shaped dict: `state`, `songid`, `file`, `title`, `artist`, `album`, `elapsed`/`duration` in seconds, `random`/`repeat`/`single`, `cover_url`, `provider` |
| `set_active(active)` | Status is polled continuously but published only while active |
| `library_source()` | Source `spotify` with `playlists`, `albums`, `podcasts` and `audiobooks` views (`kind: items`) and a `songs` view (`kind: songs`) |
| `list_library_items(content_types)` | The user's playlists, led by Liked Songs, saved albums, podcasts and audiobooks; playlists carry `tracks_available` |
| `list_library_songs()` | The user's Liked Songs as song entries |
| `list_songs_by_artist_and_album(..., content_uri)`, `get_song_by_url` | Track and episode listings and lookup through the Web API |
| `get_album_coverart`, `get_single_coverart` | Remote cover URLs from the Web API |

Methods without a Spotify equivalent (folder playback, `playlistinfo`, `queue_load`, ...) are not
implemented; the coordinator raises `NotImplementedError` for them while Spotify is active.
Folder playback always routes to the default backend.

`stop()` never raises, because the coordinator stops the active backend before switching to
another one, which must work even if the engine is down. The go-librespot engine leaves a paused
player paused: go-librespot 0.7.4 crashes when `/player/stop` is called while paused. Soloist has
no stop command, so its engine pauses, and only the box's own playback.

## Resume

Shows (podcasts and audiobooks) and single episodes resume where they stopped. The position is
kept on the box, keyed by the played content URI, in the file configured as `spotify.resume_file`
(`shared/settings/spotify_resume.json`):

* The status poll records the current episode and position while such content plays. It skips
  status read before a load finished (`_load_generation`), so the previous content's position is
  never stored for the new one.
* The file is written atomically: at most every 30 seconds while playing, and at once on pause,
  stop, content or backend switches and shutdown. The 200 most recently played entries are kept.
* Playing saved content calls `engine.load(uri, position_ms, skip_to_uri)` with the saved episode
  and position. go-librespot loads it paused at the episode, seeks, then resumes, so the start of
  the episode is not heard (its `/player/play` ignores a start position). Soloist cannot load
  paused or start within a context, see [Spotify Soloist](#spotify-soloist).
* When playback stops within 10 seconds of the end of an episode, the entry is removed, so content
  heard to the end starts over. `replay` also starts over.
* Spotify Connect playback from another device stops the tracking.

Spotify's own resume points (`resume_point`) would need the `user-read-playback-position` scope and
go-librespot to report progress, so they are not used to choose the position. Soloist does start
episodes at Spotify's resume point; the saved position wins when they differ by more than 3 s.

## Shuffle per album or playlist

Shuffle is set when content starts, from a setting of the content itself, following Version 2's
per-folder `folder.conf`. `SpotifyBackend._shuffle_for()` decides the `shuffle` passed to
`engine.load()`:

1. Shows and episodes (podcasts, audiobooks): `False`, so resuming is not mixed with shuffle.
2. Tracks: `None`, the mode stays as it is.
3. Albums, playlists, artists and Liked Songs (`SHUFFLE_TYPES`): the content's own setting, else
   the default for its type from `player.content_defaults.shuffle` (built-in `DEFAULT_SHUFFLE`:
   albums `False`, the others `True`). `null` in the configuration means `None`.

The settings are kept by `components.player.content_settings.ContentSettingsStore` in
`player.content_settings_file` (`shared/settings/content_settings.yaml`), grouped by provider and
keyed by the normalized content URI, so MPD folders can use the same store later. The RPCs are
provider-neutral, on `player.ctrl`:

| RPC | Result |
| --- | --- |
| `get_content_settings(content_uri, provider)` | `{shuffle, defaults: {shuffle}, supported: [...]}`: `shuffle` is `None` without a setting of its own |
| `set_content_settings(content_uri, provider, shuffle)` | The same; `shuffle=None` removes the setting |

Backends without content settings (MPD) raise `NotImplementedError`. The card editor shows the
setting for Spotify `play_album` content and saves it after the card. The `shuffle` RPC (the
player's shuffle button) changes only the current session, never the stored setting.

## Spotify Connect

Both engines are Spotify Connect devices, so playback can be started from any Spotify app.
The status poll detects playback that starts while the backend is inactive. The coordinator
activates a backend before it loads content, so such playback can only come from a Spotify app.
(go-librespot 0.7.4 does not report the controlling device in `play_origin_device_id`. Soloist
reports the account's playback on *other* devices too, with `is_active: false`; its engine
reports that as stopped.) The poll then selects the backend through the coordinator, which stops
MPD. Only the transition into playing triggers this, so a poll that
completes after the coordinator switched away from a playing Spotify backend does not switch back.

## Spotify Account Plugin

Engine and Web API setup and catalog search are not part of the player contract. They are registered
as the plugin `player.spotify`:

* `auth_status()`: the engine (`soloist` or `go_librespot`), whether the Jukebox reaches it
  (`engine_connected`), whether it is signed in to a Spotify account (`paired`, `None` if the engine
  cannot tell), its Spotify Connect `device_name`, and the Web API setup. With Soloist it adds
  `api_key_configured` and the updater's `update` status. Secrets are never returned.
* `set_soloist_api_key(api_key)`: stores the Soloist API key in `shared/settings/soloist.env`
  (mode 600, empty removes it) and restarts `soloist.service`. Returns the new status,
  whether Soloist restarted and any error.
* `update_soloist()`: starts `soloist-update-now.service`, which downloads a fresh build
* `set_client_id(client_id)`, `start_auth()`, `complete_auth(code_or_url)`: Web API authorization
* `search(query, types, limit)`: catalog search. The Web App card editor turns results into
  `play_album`/`play_single` card actions with `provider='spotify'`. The library search of the
  Spotify source shows them as songs, albums and playlists next to the matching saved items.

The Web App shows the Spotify settings and the card editor search only if
`player.ctrl.list_backends()` contains `spotify`.

## Pub/Sub Topics

* `playerstatus`: shared player status, published while Spotify is the active backend
* `spotify.auth_status`: the `auth_status()` result, published on registration, on setup changes and
  whenever the engine connects, disconnects or is paired with an account

## Configuration

Non-secret settings live in the `spotify:` block of `jukebox.yaml` (enable flag, engine, Soloist and
go-librespot addresses, Soloist service units and file locations, poll interval, resume file, Web API redirect port and token cache file).
The shuffle defaults and the content settings file are in the provider-neutral `player:` block. The Web API client id is
kept in `shared/settings/spotify.yaml`, loaded through its own `cfghandler` handler like the card
database. PKCE needs no client secret. The token cache is
`shared/settings/spotify-token.json`.

## Spotify Web API Constraints

Development Mode apps are subject to Spotify's February 2026 restrictions:

* Playlist contents come from `/playlists/{id}/items` (spotipy >= 2.26) and are only returned for
  playlists the user owns or collaborates on. Entries carry the track as `item` (formerly `track`);
  both are accepted. For other playlists Spotify answers `403`, which the backend turns into an
  empty track listing. Playlist library items and search results carry `tracks_available`, so the
  Web App can explain the missing tracks and still offer to play the playlist or assign it.
* Search returns at most 10 results per type. Searches pass `market=from_token`, without which
  Spotify returns no audiobooks.
* The saved shows (`/me/shows`) include the saved audiobooks, so the podcast listing leaves out
  the ids listed by `/me/audiobooks` (which spotipy has no method for). Show and audiobook objects
  carry no publisher.
* `/shows/{id}` lists an audiobook's chapters as episodes, so podcasts and audiobooks share one
  listing.
* Batch lookups are gone; the backend only uses single-item endpoints.

Playlist, album and track listings are cached for five minutes (`LISTING_TTL`), cover and
metadata lookups per URI for the lifetime of the process.

## Known Limitations

* The coordinator holds its lock during catalog calls (`list_library_items`, track listings,
  cover lookups). Uncached Spotify listings take several Web API requests, during which playback
  commands such as card swipes wait. The listing cache keeps this to the first load. Cover lookups
  are cached per URI for the lifetime of the process, so the first card list after a restart
  makes one request per Spotify card. Releasing the lock for read-only catalog calls would be a
  coordinator change.
* Second swipes of cards: the `play_album`, `play_single` and `play_folder` card aliases call
  `player.ctrl.play_album_card`, `play_single_card` and `play_folder_card`. The coordinator remembers the last card's
  content. If the same card comes again and the backend's `is_second_swipe_of(content)` agrees,
  the coordinator calls `play_second_swipe()`. The Spotify backend agrees if the content is its
  `last_played_uri` and still the engine's context or track, playing or paused. The action is
  `playermpd.second_swipe_action` (`custom` is not supported for Spotify). MPD agrees if the
  song, `('album', albumartist, album)` or `('folder', folder)` is what it loaded last and it is
  playing or paused. Play card callbacks (folder synchronisation) run for folder cards only.

## Spotify Soloist

[Spotify Soloist](https://developer.spotify.com/documentation/soloist) runs as the systemd user
service `soloist.service` with `--ws 127.0.0.1:9090`. `SoloistClient` keeps one connection to its
[WebSocket API](https://developer.spotify.com/documentation/soloist/reference/websocket-api) open
on a thread of its own (tornado), reconnects when Soloist restarts and caches the state from its
events (`auth_state`, `playback_state` and the granular `*_changed`/`position_sync` events). The
position is interpolated as `position_ms + (now - timestamp_ms) * speed`. Replies
(`command_result`, `error`) carry no request id, so commands are sent one at a time.

| Engine call | Soloist command |
| --- | --- |
| `load(uri, shuffle)` | `set_shuffle`, then `play` with `uri` (activates Soloist); once loaded, the mode is corrected (see below) |
| `resume`, `pause` | `play` without `uri`, `pause` |
| `toggle` | `pause` or `play`, from the cached state |
| `stop` | `pause`, only if Soloist is active and playing |
| `next`, `prev` | `skip_next`, `skip_prev` |
| `seek(ms)` | `seek` with `position_ms`, retried while `seek_to_restricted` |
| `set_volume` | `set_volume` (0-100) |
| `set_shuffle` | `set_shuffle` |
| `set_repeat` | `set_repeat_track`/`set_repeat_context` in the order the API requires |

Behaviour verified against Soloist 1.4.0.23 that the engine relies on:

* `play` accepts track, album, playlist, episode, show and artist URIs, `spotify:audiobook:`
  URIs are rejected (audiobooks play as `spotify:show:` URIs). An episode URI is a context of
  its own: `skip_next` pauses at its end.
* Right after `play`, a stale `playing` event can arrive before `buffering` and `playing`.
  `track_changed` is sent only sometimes (not when the first item is unchanged, nor always when
  the shuffle mode changed), but every load buffers. `seek` is refused (`seek_to_restricted`)
  until the new item is loaded, about a second later. Loading therefore waits for `track_changed`
  or a change to `buffering` (`SoloistClient.loads`), then `playing` with `seek` in
  `available_actions`. Resuming seeks only if Spotify's own resume point is more than 3 s off.
* `play` has no shuffle or start-track option. Soloist loads content with the shuffle mode the
  *previous* content was loaded with, even if `set_shuffle` was sent seconds before `play`. Once
  the content has loaded, `load` compares the mode: to play in order it turns shuffle off and
  plays the content again, to shuffle it turns shuffle on and skips to the next item, because the
  current item stays first. Whether the mode is wrong cannot be predicted, so `load` mutes
  Soloist's own stream and unmutes it on `buffering`, which names the item and the mode about 0.2 s
  before it is heard, or once the right item is buffering.
* Loading the same context again with shuffle already on repeats its shuffled order, so `load`
  turns shuffle off and on and skips to the next item.
* Liked Songs are reported as a `spotify:playlist:` context, not as the `collection` URI they were
  played with. The backend remembers that context to recognize a second swipe.
* If Spotify continues a show at another episode than the saved one, that episode is played on its
  own.
* Soloist's volume is its own stream volume and resets to 100 when it becomes active; the
  service starts it at 100 and the Jukebox volume control sets the loudness.
* Cover URLs of contexts were seen corrupted, so only well-formed item cover URLs are used.

The protocol has no version, so unknown events are logged once and otherwise ignored.

### Service, API key and updates

| File | Content |
| --- | --- |
| `shared/settings/soloist.env` | `SOLOIST_API_KEY=...`, mode 600, written by `set_soloist_api_key` or `run_register_spotify.py` |
| `~/.local/lib/soloist/soloist`, `soloist.prev` | The installed and the previous build |
| `~/.local/lib/soloist/status.json` | Updater status shown in the Web App (format in `soloist_service.py`) |
| `~/.local/share/soloist`, `~/.cache/soloist` | Soloist's own data (device identity, stored session) and cache |
| `~/.config/systemd/user/soloist*.{service,timer}` | Units written by `setup_spotify.sh` |

`soloist.service` loads the key file and is skipped (`ExecCondition`) while no key is saved.
Exit code 10 means the build expired: it is not restarted, `ExecStopPost` starts
`soloist-update-now.service` instead.

Builds expire 90 days after their build date and Spotify publishes no version information, so
`soloist_updater` re-downloads every 30 days (`soloist-update.timer` checks daily). An update:

1. downloads the archive for the platform over HTTPS from `soloist-builds.spotifycdn.com` (the
   ARM build follows the userland bitness, so a 64-bit kernel with a 32-bit userland gets arm32),
2. extracts only the `soloist` executable, checks its ELF machine type and that `--version` runs,
3. keeps an identical build as is, otherwise moves the old one to `soloist.prev` and installs the
   new one,
4. restarts Soloist once nothing plays (forced and expired updates at once), and
5. restores `soloist.prev` if the new build does not bring up its WebSocket API within a minute.

The build time is parsed from `--version` where possible (`build <unix time>`); it is only used
to show the expiry and to update earlier when fewer than 14 days are left. A lock file prevents
concurrent updates; a failed update keeps the previous dates, so the timer retries the next day.

### Developing without a Raspberry Pi

The Docker development environment does not include a Spotify engine. To work on the Soloist
engine, run Soloist by hand on any supported Linux system and point `spotify.soloist` at it:

```bash
./soloist --device-name "Dev" --api-key "$SOLOIST_API_KEY" --ws 127.0.0.1:9090
```

The tests need no Soloist: `test/player/test_spotify_soloist_client.py` runs a fake Soloist
WebSocket server, and the engine tests replay payloads recorded from Soloist 1.4.

## go-librespot REST API

go-librespot is pinned and installed by `installation/components/setup_spotify.sh`. It runs as a
systemd **user** service that outputs to ALSA's default device, which pipewire-alsa routes into the
same PipeWire session as the rest of the Jukebox. Endpoints used by the backend:

| Action | Method / path | Body |
| --- | --- | --- |
| Load and play a URI | `POST /player/play` | `{ "uri": "...", "skip_to_uri": "...", "paused": false }` |
| Resume / pause / toggle / stop | `POST /player/resume`, `/player/pause`, `/player/playpause`, `/player/stop` | - |
| Next / previous | `POST /player/next`, `/player/prev` | optional `{ "uri": "..." }` for next |
| Seek | `POST /player/seek` | `{ "position": <ms>, "relative": false }` |
| Volume | `GET` / `POST /player/volume` | `{ "volume": <n>, "relative": false }` |
| Shuffle | `POST /player/shuffle_context` | `{ "shuffle_context": true }` |
| Repeat | `POST /player/repeat_context`, `/player/repeat_track` | `{ "repeat_context": true }`, `{ "repeat_track": true }` |
| Status | `GET /status` | - (`204` without an active session) |

## See also

* [Player Backends](./player-backends.md)
* [Jukebox Apps](./coreapps.md)
* [Spotify builder guide](../builders/components/spotify.md)
