# Spotify

The Jukebox can play Spotify tracks, albums, playlists, podcasts and audiobooks from a card swipe
or the Web App, alongside the local music library. Browsing your playlists, albums, Liked Songs,
podcasts and audiobooks and searching the Spotify catalog in the Web App use the Spotify Web API.

Spotify is an **optional** player backend. The local music library (MPD) keeps working whether or
not Spotify is installed, and stays the default for existing cards.

* [Choose a playback engine](#choose-a-playback-engine)
* [Prerequisites](#prerequisites)
* [Install and enable Spotify](#install-and-enable-spotify)
* [Pair the box with your Spotify account](#pair-the-box-with-your-spotify-account)
* [Soloist updates](#soloist-updates)
* [Connect the Web API (library and search)](#connect-the-web-api-library-and-search)
* [Link a card to Spotify content](#link-a-card-to-spotify-content)
* [Troubleshooting](#troubleshooting)

## Choose a playback engine

Playback runs on a local Spotify Connect client, the *engine*. The Jukebox supports two:

| | Spotify Soloist (default) | go-librespot |
| --- | --- | --- |
| What it is | [Spotify's official](https://developer.spotify.com/documentation/soloist) headless Spotify Connect client | An unofficial open source client ([go-librespot](https://github.com/devgianlu/go-librespot)) |
| Needs | Premium account, a free Soloist API key | Premium account |
| Raspberry Pi | ARMv7 and ARM64 (Pi 2 and newer, Pi Zero 2 W), Raspberry Pi OS **Trixie** (glibc 2.38 or newer) | Also ARMv6 (Pi Zero W, Pi 1) and older systems |
| Updates | Builds expire after 90 days. The box downloads a fresh one from Spotify every 30 days, automatically | Pinned release, updated by re-running the setup script |

Use **Spotify Soloist** unless your board or system cannot run it: it is supported by Spotify,
while Spotify has been restricting unofficial clients. Both engines play the same cards; you can
switch at any time by re-running the setup script.

## Prerequisites

* A Spotify **Premium** account.
* Your Pi and the phone/computer you pair from need to be on the **same network**.
* For Soloist: a **Soloist API key**. See [Create a Soloist API key](#create-a-soloist-api-key).
* Optional, for library browsing and search: a **Spotify Developer app** (free). See
  [Create a Spotify Developer app](#create-a-spotify-developer-app).

The Soloist API key and the Developer app's Client ID are two different things: the API key lets
Soloist play, the Client ID lets the Web App browse and search your library.

### Create a Soloist API key

1. Sign in to the [Soloist API key page](https://developer.spotify.com/dashboard/soloist) of the
   Spotify for Developers dashboard with your **Premium** account.
2. Create a key. It starts with `spak_`.

Treat the key like a password: do not post it in forums or bug reports, and use your own key
for your own box.

### Create a Spotify Developer app

1. Sign in at the [Spotify Developer Dashboard](https://developer.spotify.com/dashboard) with
   your Premium account and create a new app.
2. Note the **Client ID**. The Jukebox uses the PKCE authorization flow, so no client secret is
   needed.
3. Add this exact **Redirect URI**:

   ```text
   http://127.0.0.1:8080/callback
   ```

   > [!IMPORTANT]
   > Use the IP address `127.0.0.1`, **not** `localhost` and **not** a hostname. Since Spotify's
   > OAuth migration (27 November 2025) only loopback IP redirect URIs are accepted.

4. Leave the app in **development mode** and add the Spotify account(s) that will use the box to
   the app's user **allowlist** (Dashboard → your app → User Management). In development mode only
   allowlisted accounts can authenticate.

## Install and enable Spotify

Run the setup script once:

```bash
cd ~/RPi-Jukebox-RFID/installation/components

# Spotify Soloist (default)
./setup_spotify.sh

# go-librespot
./setup_spotify.sh --engine go_librespot
```

With Soloist the script:

1. Checks that your system can run Soloist.
2. Asks you to accept that Soloist is downloaded from Spotify and that its use is subject to the
   Spotify Terms and Conditions of Use. Spotify does not allow redistributing Soloist, so every box
   downloads it itself - never share the downloaded files or include them in SD card images.
3. Downloads Soloist into `~/.local/lib/soloist` and installs it as the systemd user service
   `soloist.service`, together with the daily update check (see [Soloist updates](#soloist-updates)).
4. Enables the Spotify backend in the Jukebox configuration and asks for your **Soloist API key**.
   The input is hidden. You can also skip it and save the key in the Web App later.
5. Offers to connect the Spotify Web API right away; you can also do that later in the Web App.

The box appears in Spotify apps as **Phoniebox**. To use another name, pass it to the script, for
example `./setup_spotify.sh --device-name "Kids Room"` (letters, digits, spaces, `.`, `_` and `-`).

With go-librespot the script downloads a pinned go-librespot release, writes its configuration
and installs it as the systemd user service `go-librespot.service`. Its device name is set in
`~/.config/go-librespot/config.yml`.

The script is idempotent - re-run it to repair the installation, update go-librespot or switch
engines. Switching disables the other engine's services, so the box never appears twice in the
Spotify app. If the Jukebox service is running, the script stops it while updating the
configuration and starts it again afterwards. Run `./setup_spotify.sh --help` for all options.

Audio is routed through PipeWire, so Spotify plays out of the **same speakers** and respects the
**same volume control** as your local library. See [Audio Output](../audio.md).

### Save the Soloist API key

If you skipped the key during setup, open the Web App **Settings**. The **Spotify** card shows the
engine, whether the box is paired with an account, and whether an API key is saved. Paste the key
into **API key** and select **Save API key**: the Jukebox stores it and restarts Soloist.

The key is stored in `shared/settings/soloist.env`, readable only by your user. Without a key
Soloist does not start, the rest of the Jukebox is unaffected.

## Pair the box with your Spotify account

The box needs to be paired with your Spotify account once:

1. Open the Spotify app on your phone or computer, signed in to your Premium account, on the
   same network as the Pi.
2. Start playing any track, open the **Connect to a device** menu, and select **Phoniebox** (or
   the name you chose).
3. Audio switches to the box. The pairing is stored and reused after every reboot - you only do
   this once.

With Soloist, the Web App settings show **Spotify account: paired** once this worked.

You can keep using Spotify Connect this way afterwards: when playback is started on the box from
a Spotify app, the Jukebox stops local playback and shows the Spotify track in the Web App.

Verify the engine is running:

```bash
# Spotify Soloist
systemctl --user status soloist.service
journalctl --user-unit soloist.service -f

# go-librespot: the REST API should return playback status as JSON
curl http://localhost:3678/status
systemctl --user status go-librespot.service
journalctl --user-unit go-librespot.service -f
```

## Soloist updates

Spotify Soloist builds expire 90 days after Spotify built them, and Spotify publishes no version
information. So the box simply downloads a fresh build from Spotify every **30 days**:

* `soloist-update.timer` checks once a day (and after a reboot, if a check was missed while the
  box was off) whether an update is due.
* A new build replaces the old one once nothing is playing, at the latest after two hours. The
  previous build is kept as `~/.local/lib/soloist/soloist.prev`; if the new one does not start,
  the previous build is restored.
* If Soloist stops because its build expired, for example after the box was switched off for
  months, a fresh build is downloaded at once. This needs an internet connection; local music
  keeps working meanwhile.
* A failed update is retried every day. The Web App shows the error.

The **Updates** section of the Spotify card in the Web App settings shows the installed version,
when it was downloaded and when the next update is due. **Update now** downloads a fresh build
immediately. On the command line:

```bash
# Update status
cat ~/.local/lib/soloist/status.json

# Update now
systemctl --user start soloist-update-now.service

# Update logs
journalctl --user-unit soloist-update.service --user-unit soloist-update-now.service
```

> [!NOTE]
> Spotify does not publish checksums or signatures for Soloist downloads
> ([soloist#31](https://github.com/spotify/soloist/issues/31)). The box only downloads from
> Spotify's servers over HTTPS and checks that the download is a Soloist executable for your
> CPU; the SHA-256 of the installed build is recorded in `status.json`.

## Connect the Web API (library and search)

Open the Web App **Settings**. The **Spotify** card shows whether the engine and the Web API are
connected.

1. Enter the **Client ID** of your Developer app and save it.
2. Select **Connect Spotify** and approve the access in the page that opens.
3. Spotify redirects to a page starting with `http://127.0.0.1:8080/callback`, which usually fails
   to load on your phone or computer. Copy its full address, paste it into the Web App and select
   **Complete connection**.

The access token is stored and refreshed automatically. Connect the same account the box is
paired with, so the library shows what the box plays.

## Link a card to Spotify content

Spotify content is assigned to cards like local music:

* **From the library:** in the Web App library, open the **Spotify** source and select one of your
  playlists or saved albums. Assign it to a card, or assign a single track from its track list.
  The **Songs** tab lists your Liked Songs; select one to play it or assign it to a card. To play
  all of them, use **Liked Songs** at the top of the playlists. The **Podcasts** and
  **Audiobooks** tabs list the shows and audiobooks you saved in Spotify; assign a whole one, or a
  single episode or chapter.
* **By search:** in the Web App library, open the **Spotify** source and the search. Choose
  **Your library** to filter your saved items, or **All of Spotify** to search the whole Spotify
  catalog for the type of the selected tab: albums on **Albums**, playlists on **Playlists**,
  songs on **Songs**, and so on. Select a song to play it, or any other result to see its tracks,
  episodes or chapters. Artists are found on the **Albums** tab. In the card editor, choose
  **Play music** and use **Search Spotify** to search all types at once and assign a result
  directly. An artist card plays that artist's music, shuffled by default.
* **By link:** paste a Spotify link into **Search Spotify** in the card editor (in the Spotify
  app: **Share › Copy link**). This also works for content that search does not find, such as
  Spotify's own playlists like "This Is …" or "… Radio": Spotify does not share them with apps
  like the Jukebox in search results or track lists, but they play.

### Albums play in order, playlists shuffled

When Spotify content starts, from a card or the Web App, the Jukebox sets the shuffle mode for it:

| Content | Default |
| --- | --- |
| Albums | In order |
| Playlists, Liked Songs, artists | Shuffled |
| Podcasts and audiobooks | Never shuffled (they continue where they stopped) |
| Single songs | Shuffle stays as it is |

To change it for one album or playlist, open a card for it in the card editor and choose
**Shuffle**: **Always shuffle**, **Never shuffle**, or the default. The setting is saved with the
card, but belongs to the album or playlist: every card for it, and playing it from the library,
use it. The settings are kept in `shared/settings/content_settings.yaml`.

The shuffle button in the player changes only what is playing now; the next swipe of the card
starts with the album's own setting again.

To change the defaults, set them in `shared/settings/jukebox.yaml` (`true` = shuffled,
`false` = in order, `null` = leave shuffle as it is) and restart the Jukebox:

```yaml
player:
  content_defaults:
    shuffle:
      album: false
      playlist: true
      artist: true
      # Liked Songs
      collection: true
```

### Podcasts and audiobooks continue where they stopped

A podcast, audiobook or single episode continues where it stopped the next time it is played,
for example with the next swipe of its card. The Jukebox keeps the position itself in
`shared/settings/spotify_resume.json`, so it continues where the box stopped, even if you listened
elsewhere in the Spotify app meanwhile. Once the last episode or chapter has been heard to the
end, the next play starts from the beginning. A podcast starts with its newest episode.

Audiobooks need access to them in your Spotify plan (in some countries an Audiobooks add-on or
listening hours). Without it, an audiobook card does not play.

Cards store the Spotify URI together with the provider `spotify`, for example in
`shared/settings/cards.yaml`:

```yaml
'0001234567':
  alias: play_album
  args: [Daft Punk, Discovery, 'spotify:album:2noRn2Aes5aoNVsU6iWThc', spotify]
'0001234568':
  alias: play_single
  args: ['spotify:track:4uLU6hMCjMI75M1A2tKUQC', spotify]
```

Share links such as `https://open.spotify.com/album/...` are accepted as well, including
`https://open.spotify.com/audiobook/...` links. Spotify plays audiobooks as shows, so their cards
store `spotify:show:...` URIs. Cards work with both engines.

Cards registered with the `play_spotify` alias of earlier versions of this integration are
converted to `play_single` cards when you run `setup_spotify.sh`.

All player controls work the same for Spotify and local music: the Web App player, GPIO buttons,
volume, the stop-player and sleep timers, and the idle shutdown, which treats Spotify playback as
activity.

### Swiping a card again resumes it

Taking a Spotify card off the reader pauses it. Putting the same card back on continues where it
paused, like local album, song and folder cards. More precisely, swiping the same card again runs the box's
second-swipe action, `playermpd.second_swipe_action` in `shared/settings/jukebox.yaml`. The
default, `toggle`, resumes paused content and pauses playing content. Set it to `none` to start
cards over every time.

It counts as swiping the same card again if no other card was swiped in between and Spotify
still plays or has paused that content. After a different card, or music started from a phone
with Spotify Connect, the card starts from the beginning. Podcasts and audiobooks continue where
they stopped either way.

## Troubleshooting

* **"Premium required" / playback does not start.** Spotify playback requires Premium. Confirm the
  account the box is paired with is the Premium account.
* **Only one thing plays at a time.** The box has a single audio output. Starting Spotify stops
  local playback and vice versa - this is expected.
* **"Soloist is not running" in the settings.** Check that an API key is saved. Then check the log:
  `journalctl --user-unit soloist.service -e`. A key that was mistyped or revoked shows up there;
  save the right key in the Web App.
* **The setup script says Soloist cannot run here.** Soloist needs an ARMv7 or ARM64 board and
  Raspberry Pi OS Trixie (glibc 2.38 or newer). Use `./setup_spotify.sh --engine go_librespot`, or
  upgrade the system.
* **An update failed.** The Web App settings show the error. Check the network, then select
  **Update now** or wait for the next daily check. Details:
  `journalctl --user-unit soloist-update.service --user-unit soloist-update-now.service`.
* **The device does not appear in the Spotify app.** Make sure the Pi and your phone/computer are
  on the same network. Guest networks and Wi-Fi "client isolation" hide devices from each other;
  so can a VPN on your phone. Then check the engine's log (see
  [Pair the box](#pair-the-box-with-your-spotify-account)).
* **The box appears twice in the Spotify app.** Only one engine should run. Re-run
  `./setup_spotify.sh` with the engine you want; it disables the other one.
* **The Spotify library is empty / search returns nothing.** Check the Web API status in the
  settings. Confirm the Client ID, that the redirect URI in the Developer app is exactly
  `http://127.0.0.1:8080/callback` (IP, not `localhost`), and that the account is on the app's
  allowlist.
* **A playlist shows no tracks.** For apps in development mode, Spotify only returns the contents
  of playlists you own or collaborate on. Opening another playlist explains this; it can still be
  played and assigned to cards.
* **The Web API needs to be connected again after an update.** The Jukebox requests read access to
  your playlists, saved albums and Liked Songs. A token from an earlier version without these permissions is not
  used, so connect again in the settings.
* **Spotify stops when you log out of SSH.** The engine runs as a user service. Enable lingering so
  it keeps running: `sudo loginctl enable-linger $USER`.
* **Pair with another account.** Select the box in the Spotify app of the other account. To
  remove the stored pairing of Soloist entirely, stop it (`systemctl --user stop soloist.service`),
  delete `~/.local/share/soloist` and start it again.

> [!NOTE]
> Soloist only accepts the API key as a command line argument, so other programs on the box
> that can list processes can see it while Soloist runs. On a box with a single user this is no
> concern; do not give untrusted people a login on the box.

## See also

* [Concepts](../concepts.md)
* [Audio Output](../audio.md)
* [Card Database](../card-database.md)
* Developer notes: [Spotify backend](../../developers/spotify.md),
  [Player Backends](../../developers/player-backends.md)
