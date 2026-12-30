import { expect, test } from '@playwright/test';

const rpcResults = {
  get_app_settings: { show_covers: false },
  get_autohotspot_status: 'inactive',
  get_disk_usage: { used: 8_000, total: 32_000 },
  get_folder_content: [
    {
      name: 'Albums',
      relpath: 'Music/Rock/Albums',
      type: 'directory',
    },
    {
      name: 'sample.mp3',
      relpath: 'Music/Rock/sample.mp3',
      type: 'file',
    },
  ],
  get_ip_address: '192.168.1.42',
  get_outputs: {
    active_sink: 'speaker',
    sink_list: [
      { alias: 'Built-in speaker', pulse_sink_name: 'speaker' },
      { alias: 'USB audio', pulse_sink_name: 'usb' },
    ],
  },
  get_soft_max_volume: 80,
  get_state: {
    enabled: false,
    remaining_seconds: 0,
    running: false,
  },
  get_volume: 42,
  get_single_coverart: 'test-cover.png',
  list_albums: [
    { albumartist: 'Daft Punk', album: ['Discovery', 'Random Access Memories'] },
    { albumartist: 'Massive Attack', album: 'Mezzanine' },
  ],
  list_songs_by_artist_and_album: [
    {
      album: 'Bedtime Stories',
      artist: 'Storyteller',
      duration: 180,
      file: 'service:track:chapter-one',
      provider: 'streaming',
      title: 'Chapter One',
      track: '1',
    },
  ],
  list_cards: {
    '0001234567': {
      action: { args: [] },
      from_alias: '',
      func: 'play',
    },
  },
};

const socketEvents = {
  'batt_status': { charging: false, soc: 76 },
  'core.plugins.loaded': { battmon: true },
  'core.version': '3.7.0-alpha',
  'host.temperature.cpu': '47.2',
  'host.timer.cputemp': { enabled: true },
  'playerstatus': {
    album: 'Discovery',
    artist: 'Daft Punk',
    duration: '224',
    elapsed: '42',
    file: 'Daft Punk/Discovery/One More Time.mp3',
    random: '0',
    repeat: '0',
    single: '0',
    songid: '1',
    state: 'play',
    title: 'One More Time',
  },
  'volume.level': { mute: false, volume: 42 },
};

async function mockBackend(
  page,
  {
    failRpc = false,
    rpcGate,
    showCovers = false,
    soloist = false,
    spotify = false,
    streamingLibrary = false,
    timerEvents = {},
  } = {},
) {
  const eventSockets = new Set();
  const libraryCalls = [];
  const rpcCalls = [];
  const subscribedTopics = new Set();

  await page.addInitScript(() => {
    window.localStorage.setItem('i18nextLng', 'en');
  });

  await page.route('**/api/v1/library/entries**', async route => {
    const requestUrl = new URL(route.request().url());
    libraryCalls.push(requestUrl.searchParams.get('folder'));
    await route.fulfill({
      body: JSON.stringify({
        entries: rpcResults.get_folder_content,
      }),
      contentType: 'application/json',
      status: 200,
    });
  });

  await page.route('**/api/v1/rpc', async route => {
    const request = route.request();
    const payload = request.postDataJSON();
    rpcCalls.push(payload);

    if (rpcGate) {
      await rpcGate;
    }

    if (failRpc) {
      await route.fulfill({
        body: JSON.stringify({ error: 'Backend unavailable' }),
        contentType: 'application/json',
        status: 503,
      });
      return;
    }

    const key = payload.method || payload.plugin;
    let result = rpcResults[key] ?? null;
    if (key === 'get_app_settings') {
      result = { show_covers: showCovers };
    }
    if (key === 'lookup') {
      const { link } = payload.kwargs;
      if (!link.includes('37i9dQZF1DXcBWIGoYBM5M')) {
        await route.fulfill({
          body: JSON.stringify({ id: payload.id, error: { message: `Not a valid Spotify reference: '${link}'` } }),
          contentType: 'application/json',
        });
        return;
      }
      result = {
        album: null,
        artists: ['Spotify'],
        cover_url: null,
        duration_ms: null,
        name: "Today's Top Hits",
        type: 'playlist',
        uri: 'spotify:playlist:37i9dQZF1DXcBWIGoYBM5M',
      };
    }
    if (key === 'get_content_settings' || key === 'set_content_settings') {
      // Albums play in order and playlists shuffled unless set otherwise
      result = {
        shuffle: payload.kwargs.shuffle ?? null,
        defaults: { shuffle: payload.kwargs.content_uri.includes(':playlist:') },
        supported: ['shuffle'],
      };
    }
    if (key === 'list_library_sources') {
      result = [
        {
          id: 'mpd',
          label: 'Local',
          views: [
            {
              id: 'albums',
              label: 'Albums',
              kind: 'items',
              content_types: ['album'],
            },
            {
              id: 'folders',
              label: 'Folders',
              kind: 'folders',
              content_types: [],
            },
          ],
        },
        ...(spotify ? [{
          id: 'spotify',
          label: 'Spotify',
          views: [
            {
              id: 'playlists',
              label: 'Playlists',
              kind: 'items',
              content_types: ['playlist'],
            },
            {
              id: 'albums',
              label: 'Albums',
              kind: 'items',
              content_types: ['album'],
            },
            {
              id: 'songs',
              label: 'Songs',
              kind: 'songs',
              content_types: [],
            },
            {
              id: 'podcasts',
              label: 'Podcasts',
              kind: 'items',
              content_types: ['podcast'],
            },
            {
              id: 'audiobooks',
              label: 'Audiobooks',
              kind: 'items',
              content_types: ['audiobook'],
            },
          ],
        }] : []),
        ...(streamingLibrary ? [{
          id: 'streaming',
          label: 'Streaming',
          views: [
            {
              id: 'playlists',
              label: 'Playlists',
              kind: 'items',
              content_types: ['playlist'],
            },
          ],
        }] : []),
      ];
    }
    if (key === 'list_backends') {
      result = ['mpd', ...(spotify ? ['spotify'] : [])];
    }
    const soloistStatus = apiKeyConfigured => ({
      engine: 'soloist',
      engine_connected: true,
      paired: false,
      device_name: 'Phoniebox',
      client_id_configured: false,
      web_api_connected: false,
      api_key_configured: apiKeyConfigured,
      update: {
        last_download: '2026-11-27T18:05:00+00:00',
        next_update: '2026-12-27T18:05:00+00:00',
        version: 'soloist 1.4.0.23 build 1795802503 (20261127) (gcedbef4d51) (linux/arm)',
      },
    });
    if ((key === 'auth_status' || key === 'set_client_id') && soloist) {
      result = soloistStatus(false);
    } else if (key === 'auth_status' || key === 'set_client_id') {
      result = {
        engine: 'go_librespot',
        engine_connected: true,
        paired: null,
        device_name: null,
        client_id_configured: key === 'set_client_id',
        web_api_connected: false,
      };
    }
    if (key === 'set_soloist_api_key') {
      result = { status: soloistStatus(true), restarted: true, error: null };
    }
    if (key === 'update_soloist') {
      result = { started: true, error: null };
    }
    if (key === 'search' && payload.plugin === 'spotify') {
      result = [
        {
          album: 'Discovery',
          artists: ['Daft Punk'],
          cover_url: '/cover-cache/test-cover.png',
          duration_ms: 320000,
          name: 'One More Time',
          type: 'track',
          uri: 'spotify:track:0DiWol3AO6WpXZgp0goxAV',
        },
        {
          album: 'Discovery',
          artists: ['Daft Punk'],
          cover_url: null,
          name: 'Discovery',
          type: 'album',
          uri: 'spotify:album:2noRn2Aes5aoNVsU6iWThc',
        },
        {
          album: null,
          artists: ['Daft Punk'],
          cover_url: null,
          name: 'Daft Punk',
          tracks_available: false,
          type: 'artist',
          uri: 'spotify:artist:4tZwfgrHOc3mvqYlEYSvVi',
        },
        {
          album: null,
          artists: ['Someone'],
          cover_url: null,
          name: 'Daft Punk Mix',
          tracks_available: false,
          type: 'playlist',
          uri: 'spotify:playlist:mix',
        },
        {
          album: null,
          artists: [],
          cover_url: null,
          name: 'Daft Punk Stories Podcast',
          type: 'show',
          uri: 'spotify:show:dpstories',
        },
        {
          album: null,
          artists: ['A Biographer'],
          cover_url: null,
          name: 'Daft Punk: The Audiobook',
          type: 'audiobook',
          uri: 'spotify:show:dpbook',
        },
      ].filter(({ type }) => (
        // Like Spotify, only return the requested types
        (payload.kwargs?.types || 'track,album,artist,playlist,show,audiobook').split(',').includes(type)
      ));
    }
    if (key === 'list_songs_by_artist_and_album' && payload.kwargs.content_uri?.startsWith('spotify:artist:')) {
      // Spotify refuses an artist's top tracks to the app
      result = [];
    }
    if (key === 'list_songs_by_artist_and_album' && payload.kwargs.content_uri === 'spotify:playlist:theirs') {
      result = [];
    }
    if (key === 'list_songs_by_artist_and_album' && payload.kwargs.content_uri === 'spotify:show:beach') {
      result = [1, 2].map(chapter => ({
        album: 'The Beach and Other Stories',
        artist: 'The Beach and Other Stories',
        duration: 300,
        file: `spotify:episode:chapter${chapter}`,
        provider: 'spotify',
        title: `Chapter ${chapter}`,
        track: null,
      }));
    }
    if (key === 'list_library_songs' && payload.kwargs.provider === 'spotify') {
      result = [
        {
          artist: 'The Cranberries',
          cover_url: '/cover-cache/test-cover.png',
          duration: 271,
          file: 'spotify:track:dreams',
          provider: 'spotify',
          title: 'Dreams',
        },
        {
          artist: 'BØRNS',
          cover_url: null,
          duration: 218,
          file: 'spotify:track:electric',
          provider: 'spotify',
          title: 'Electric Love',
        },
      ];
    }
    if (key === 'list_library_items') {
      const localItems = rpcResults.list_albums.flatMap(entry => (
        (Array.isArray(entry.album) ? entry.album : [entry.album]).map(album => ({
          ...entry,
          album,
          content_type: 'album',
          provider: 'mpd',
        }))
      ));
      const spotifyItems = spotify ? [
        {
          albumartist: 'Me',
          album: 'Road Trip',
          content_type: 'playlist',
          content_uri: 'spotify:playlist:mine',
          provider: 'spotify',
          tracks_available: true,
        },
        {
          albumartist: 'triple j',
          album: 'Hottest 100',
          content_type: 'playlist',
          content_uri: 'spotify:playlist:theirs',
          provider: 'spotify',
          tracks_available: false,
        },
        {
          albumartist: null,
          album: 'Dinner with the Heelers',
          content_type: 'podcast',
          content_uri: 'spotify:show:heelers',
          provider: 'spotify',
        },
        {
          albumartist: 'Bluey',
          album: 'The Beach and Other Stories',
          content_type: 'audiobook',
          content_uri: 'spotify:show:beach',
          provider: 'spotify',
        },
      ] : [];
      const streamingItems = streamingLibrary ? [{
        albumartist: 'Family',
        album: 'Bedtime Stories',
        content_type: 'playlist',
        content_uri: 'service:playlist:bedtime',
        provider: 'streaming',
      }] : [];
      result = [...localItems, ...spotifyItems, ...streamingItems].filter(item => (
        (!payload.kwargs.provider || item.provider === payload.kwargs.provider) &&
        (
          !payload.kwargs.content_types ||
          payload.kwargs.content_types.includes(item.content_type)
        )
      ));
    }
    await route.fulfill({
      body: JSON.stringify({
        id: payload.id,
        result,
      }),
      contentType: 'application/json',
      status: 200,
    });
  });

  await page.route('**/cover-cache/test-cover.png', route => route.fulfill({
    contentType: 'image/png',
    path: 'public/logo192.png',
    status: 200,
  }));

  await page.routeWebSocket('**/api/v1/events', socket => {
    eventSockets.add(socket);
    socket.onMessage(message => {
      const payload = JSON.parse(message);
      if (payload.type !== 'subscribe') {
        return;
      }

      payload.topics.forEach(topic => {
        subscribedTopics.add(topic);
        const events = { ...socketEvents, ...timerEvents };
        if (topic in events) {
          socket.send(JSON.stringify({
            type: 'event',
            topic,
            data: events[topic],
          }));
        }
      });
    });
  });

  const publishEvent = (topic, data) => {
    eventSockets.forEach(socket => {
      socket.send(JSON.stringify({
        type: 'event',
        topic,
        data,
      }));
    });
  };

  return {
    libraryCalls,
    publishEvent,
    rpcCalls,
    subscribedTopics,
  };
}

async function expectStableLayout(page) {
  await expect(page.locator('#root')).not.toBeEmpty();
  await expect(page.locator('.MuiBottomNavigation-root')).toBeVisible();

  const layout = await page.evaluate(() => {
    const actions = Array.from(
      document.querySelectorAll('.MuiBottomNavigationAction-root'),
      element => element.getBoundingClientRect(),
    );
    const nav = document.querySelector('.MuiBottomNavigation-root')
      .getBoundingClientRect();
    const actionRows = Array.from(document.querySelectorAll('.MuiListItem-root'));

    return {
      horizontalOverflow: document.documentElement.scrollWidth > window.innerWidth,
      navWithinViewport: nav.top >= 0 && nav.bottom <= window.innerHeight + 1,
      overlappingContentActions: actionRows.some(row => {
        const text = row.querySelector('.MuiListItemText-root');
        const action = row.querySelector(
          '.MuiButton-root, .MuiIconButton-root, .MuiSwitch-root',
        );
        if (!text || !action) {
          return false;
        }

        const textRect = text.getBoundingClientRect();
        const actionRect = action.getBoundingClientRect();
        return (
          textRect.left < actionRect.right &&
          textRect.right > actionRect.left &&
          textRect.top < actionRect.bottom &&
          textRect.bottom > actionRect.top
        );
      }),
      overlappingActions: actions.some((action, index) => (
        actions.slice(index + 1).some(other => (
          action.left < other.right &&
          action.right > other.left &&
          action.top < other.bottom &&
          action.bottom > other.top
        ))
      )),
    };
  });

  expect(layout).toEqual({
    horizontalOverflow: false,
    navWithinViewport: true,
    overlappingContentActions: false,
    overlappingActions: false,
  });
}

async function expectAbove(top, bottom) {
  const [topBox, bottomBox] = await Promise.all([
    top.boundingBox(),
    bottom.boundingBox(),
  ]);

  expect(topBox.y + topBox.height).toBeLessThanOrEqual(bottomBox.y);
}

function collectConsoleErrors(page) {
  const errors = [];
  page.on('console', message => {
    if (message.type() === 'error') {
      errors.push(message.text());
    }
  });
  return errors;
}

const routes = [
  {
    name: 'player',
    path: '/',
    ready: '#player',
    text: 'One More Time',
  },
  {
    name: 'library',
    path: '/#/library',
    ready: '#library',
    text: 'Discovery',
  },
  {
    name: 'cards',
    path: '/#/cards',
    ready: '#cards',
    text: '0001234567',
  },
  {
    name: 'settings',
    path: '/#/settings',
    ready: '#settings',
    text: '192.168.1.42',
  },
];

for (const route of routes) {
  test(`${route.name} route renders`, async ({ page }) => {
    const consoleErrors = collectConsoleErrors(page);
    await mockBackend(page);
    await page.goto(route.path);
    await expect(page.locator(route.ready)).toBeVisible();
    await expect(page.getByText(route.text, { exact: false }).first()).toBeVisible();
    await expectStableLayout(page);
    if (route.name === 'library') {
      await expectAbove(
        page.getByRole('tab', { name: 'Overview' }),
        page.getByText('Discovery', { exact: true }),
      );
    }
    if (route.name === 'cards') {
      await expectAbove(
        page.getByRole('heading', { name: 'Cards' }),
        page.getByText('0001234567', { exact: true }),
      );
    }
    await expect(page).toHaveScreenshot(`${route.name}.png`);
    expect(consoleErrors).toEqual([]);
  });
}

test('bottom navigation changes routes', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  await mockBackend(page);
  await page.goto('/');

  await page.getByRole('link', { name: 'Library' }).click();
  await expect(page).toHaveURL(/#\/library\/overview$/);

  await page.getByRole('link', { name: 'Cards' }).click();
  await expect(page).toHaveURL(/#\/cards$/);

  await page.getByRole('link', { name: 'Settings' }).click();
  await expect(page).toHaveURL(/#\/settings$/);
  expect(consoleErrors).toEqual([]);
});

test('player backdrop covers its full width across the md breakpoint', async ({ page }, testInfo) => {
  test.skip(testInfo.project.name !== 'desktop');
  const consoleErrors = collectConsoleErrors(page);
  await page.setViewportSize({ width: 800, height: 800 });
  await mockBackend(page, { showCovers: true });
  await page.goto('/');

  await expect(page.locator('#player img')).toBeVisible();
  for (const width of [800, 899, 900]) {
    await page.setViewportSize({ width, height: 800 });
    const [playerBox, backdropBox] = await Promise.all([
      page.locator('#player').boundingBox(),
      page.getByTestId('player-backdrop').boundingBox(),
    ]);

    expect(backdropBox.x).toBeCloseTo(playerBox.x, 0);
    expect(backdropBox.width).toBeCloseTo(playerBox.width, 0);
    expect(playerBox.width).toBeCloseTo(width < 900 ? width : width / 2, 0);
  }

  await page.setViewportSize({ width: 899, height: 800 });
  await expect(page).toHaveScreenshot('player-899.png');
  expect(consoleErrors).toEqual([]);
});

test('encoded library folder routes preserve the folder path', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  const { libraryCalls } = await mockBackend(page);
  await page.goto('/#/library/folders/Music%2FRock');

  await expect.poll(() => libraryCalls).toContain('Music/Rock');
  await expect(page).toHaveURL(/#\/library\/mpd\/folders\/Music%2FRock$/);
  await expect(page.getByRole('link', { name: 'Library' })).toHaveClass(/Mui-selected/);
  await expect(page.getByText('sample.mp3')).toBeVisible();
  await expectStableLayout(page);
  expect(consoleErrors).toEqual([]);
});

test('local library tabs replace the current nested route', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  await mockBackend(page);
  await page.goto('/#/library/mpd/folders/Music%2FRock?cardId=123');

  await page.getByRole('tab', { name: 'Albums' }).click();

  await expect(page).toHaveURL(/#\/library\/mpd\/albums\?cardId=123$/);
  await expect(page.getByText('Discovery', { exact: true })).toBeVisible();
  expect(consoleErrors).toEqual([]);
});

test('library playback preserves provider and content URI', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  const { rpcCalls } = await mockBackend(page, { streamingLibrary: true });
  await page.goto('/#/library');

  await expect(
    page.getByRole('heading', { name: 'Streaming Playlists' }),
  ).toBeVisible();
  await page.getByRole('tab', { name: 'Streaming' }).click();
  await expect(page).toHaveURL(/#\/library\/streaming\/playlists$/);

  await page.getByText('Bedtime Stories', { exact: true }).click();
  await expect(page.getByText('Chapter One', { exact: true })).toBeVisible();
  await page.getByRole('button', { name: 'Play' }).click();

  await expect.poll(() => (
    rpcCalls.find(call => call.method === 'play_album')?.kwargs
  )).toEqual({
    album: 'Bedtime Stories',
    albumartist: 'Family',
    content_uri: 'service:playlist:bedtime',
    provider: 'streaming',
  });
  expect(consoleErrors).toEqual([]);
});

test('Spotify search assigns provider-aware album cards', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  const { rpcCalls } = await mockBackend(page, { spotify: true });
  await page.goto('/#/cards/0001234567/edit');

  await page.getByLabel('Actions').selectOption('play_music');
  await page.getByRole('textbox', { name: 'Search Spotify' }).fill('discovery');
  await page.keyboard.press('Enter');
  await expect.poll(() => (
    rpcCalls.find(call => call.method === 'search')?.kwargs
  )).toEqual({ query: 'discovery', types: 'track,album,artist,playlist,show,audiobook' });

  await page.getByRole('button', { name: 'Discovery' }).click();
  await expect(page.getByText('Selected album')).toBeVisible();
  await page.getByRole('button', { name: 'Save' }).click();

  await expect.poll(() => (
    rpcCalls.find(call => call.plugin === 'register_card')?.kwargs
  )).toEqual({
    args: ['Daft Punk', 'Discovery', 'spotify:album:2noRn2Aes5aoNVsU6iWThc', 'spotify'],
    card_id: '0001234567',
    cmd_alias: 'play_album',
    overwrite: true,
  });
  // The shuffle setting was left alone, so it is not written
  expect(rpcCalls.filter(call => call.method === 'set_content_settings')).toEqual([]);
  expect(consoleErrors).toEqual([]);
});

test('Spotify album cards set the shuffle mode of their album', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  const { rpcCalls } = await mockBackend(page, { spotify: true });
  await page.goto('/#/cards/0001234567/edit');

  await page.getByLabel('Actions').selectOption('play_music');
  await page.getByRole('textbox', { name: 'Search Spotify' }).fill('discovery');
  await page.keyboard.press('Enter');
  await page.getByRole('button', { name: 'Discovery' }).click();

  const shuffle = page.getByRole('combobox', { name: 'Shuffle' });
  await expect(shuffle).toHaveText('Default: in order');
  await expect(page.getByText('Applies to this album or playlist on every card and in the library.')).toBeVisible();
  await shuffle.click();
  await page.getByRole('option', { name: 'Always shuffle' }).click();
  await expect(shuffle).toHaveText('Always shuffle');
  // Nothing is stored before the card is saved
  expect(rpcCalls.filter(call => call.method === 'set_content_settings')).toEqual([]);

  await page.getByRole('button', { name: 'Save' }).click();
  await expect.poll(() => (
    rpcCalls.find(call => call.method === 'set_content_settings')?.kwargs
  )).toEqual({ content_uri: 'spotify:album:2noRn2Aes5aoNVsU6iWThc', provider: 'spotify', shuffle: true });
  const order = rpcCalls.map(call => call.method || call.plugin)
    .filter(name => ['register_card', 'set_content_settings'].includes(name));
  expect(order).toEqual(['register_card', 'set_content_settings']);
  expect(consoleErrors).toEqual([]);
});

test('Spotify tracks have no shuffle setting', async ({ page }) => {
  const { rpcCalls } = await mockBackend(page, { spotify: true });
  await page.goto('/#/cards/0001234567/edit');

  await page.getByLabel('Actions').selectOption('play_music');
  await page.getByRole('textbox', { name: 'Search Spotify' }).fill('one more time');
  await page.keyboard.press('Enter');
  await page.getByRole('button', { name: /^One More Time/ }).click();

  await expect(page.getByText('Selected song')).toBeVisible();
  await expect(page.getByRole('combobox', { name: 'Shuffle' })).toHaveCount(0);
  expect(rpcCalls.filter(call => call.method === 'get_content_settings')).toEqual([]);
});

test('Spotify artists are found with albums and assigned like them', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  const { rpcCalls } = await mockBackend(page, { spotify: true });
  const searches = () => rpcCalls.filter(call => call.method === 'search').map(call => call.kwargs);

  // Library: the Albums tab finds artists too, listed first
  await page.goto('/#/library/spotify/albums');
  await page.getByRole('button', { name: 'Show search' }).click();
  await page.getByRole('button', { name: 'All of Spotify' }).click();
  await page.getByRole('textbox', { name: 'Search all of Spotify' }).fill('daft');
  await expect(page.getByRole('heading', { name: 'Artists' })).toBeVisible();
  await expect.poll(searches).toEqual([{ query: 'daft', types: 'artist,album' }]);
  await page.getByRole('button', { name: /^Daft Punk/ }).click();
  await expect(page.getByText("Spotify doesn't share an artist's top tracks with this app.", { exact: false })).toBeVisible();

  // Card editor: an artist is assigned like an album, with its shuffle setting
  await page.goto('/#/cards/0001234567/edit');
  await page.getByLabel('Actions').selectOption('play_music');
  await page.getByRole('textbox', { name: 'Search Spotify' }).fill('daft');
  await page.keyboard.press('Enter');
  await expect(page.getByRole('button', { name: 'Daft Punk', exact: true }).getByText('Artist')).toBeVisible();
  await page.getByRole('button', { name: 'Daft Punk', exact: true }).click();
  await expect(page.getByText('Selected album')).toBeVisible();
  await expect(page.getByRole('combobox', { name: 'Shuffle' })).toBeVisible();
  await page.getByRole('button', { name: 'Save' }).click();
  await expect.poll(() => (
    rpcCalls.find(call => call.plugin === 'register_card')?.kwargs.args
  )).toEqual(['Daft Punk', 'Daft Punk', 'spotify:artist:4tZwfgrHOc3mvqYlEYSvVi', 'spotify']);
  expect(consoleErrors).toEqual([]);
});

test('Pasted Spotify links are looked up instead of searched for', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  const { rpcCalls } = await mockBackend(page, { spotify: true });
  await page.goto('/#/cards/0001234567/edit');

  await page.getByLabel('Actions').selectOption('play_music');
  const searchBox = page.getByRole('textbox', { name: 'Search Spotify' });
  await expect(page.getByText('Or paste a Spotify link', { exact: false })).toBeVisible();

  await searchBox.fill('https://open.spotify.com/playlist/37i9dQZF1DXcBWIGoYBM5M?si=abc');
  await page.keyboard.press('Enter');
  await expect.poll(() => rpcCalls.find(call => call.method === 'lookup')?.kwargs)
    .toEqual({ link: 'https://open.spotify.com/playlist/37i9dQZF1DXcBWIGoYBM5M?si=abc' });
  expect(rpcCalls.filter(call => call.method === 'search')).toEqual([]);

  await page.getByRole('button', { name: "Today's Top Hits" }).click();
  await expect(page.getByText('Selected album')).toBeVisible();
  await page.getByRole('button', { name: 'Save' }).click();
  await expect.poll(() => (
    rpcCalls.find(call => call.plugin === 'register_card')?.kwargs.args
  )).toEqual(['Spotify', "Today's Top Hits", 'spotify:playlist:37i9dQZF1DXcBWIGoYBM5M', 'spotify']);
  expect(consoleErrors).toEqual([]);
});

test('A link that is not to Spotify content says so', async ({ page }) => {
  await mockBackend(page, { spotify: true });
  await page.goto('/#/cards/0001234567/edit');

  await page.getByLabel('Actions').selectOption('play_music');
  await page.getByRole('textbox', { name: 'Search Spotify' }).fill('spotify:podcast:nothing');
  await page.keyboard.press('Enter');

  await expect(page.getByText('This is not a Spotify link to a song', { exact: false })).toBeVisible();
});

test('Spotify search results keep their type chips in view', async ({ page }) => {
  await mockBackend(page, { spotify: true });
  const longText = 'Julia Donaldson Sings the Gruffalo and Other Favourite Picture Book Songs '.repeat(3);
  await page.route('**/api/v1/rpc', async route => {
    const payload = route.request().postDataJSON();
    if (payload.plugin !== 'spotify' || payload.method !== 'search') {
      await route.fallback();
      return;
    }
    await route.fulfill({
      body: JSON.stringify({
        id: payload.id,
        result: [{
          album: longText,
          artists: ['Julia Donaldson', 'The Gruffalo & Friends'],
          cover_url: null,
          duration_ms: 180000,
          name: `The Gruffalo ${longText}`,
          type: 'track',
          uri: 'spotify:track:gruffalo',
        }],
      }),
      contentType: 'application/json',
    });
  });
  await page.goto('/#/cards/0001234567/edit');

  await page.getByLabel('Actions').selectOption('play_music');
  await page.getByRole('textbox', { name: 'Search Spotify' }).fill('gruffalo');
  await page.keyboard.press('Enter');

  const chip = page.getByRole('button', { name: /^The Gruffalo/ }).getByText('Track', { exact: true });
  await expect(chip).toBeVisible();
  // Long names are truncated instead of widening the card, which clips what sticks out
  const card = page.locator('.MuiPaper-root').filter({ has: chip }).last();
  const [chipBox, cardBox] = await Promise.all([chip.boundingBox(), card.boundingBox()]);
  expect(chipBox.x + chipBox.width).toBeLessThanOrEqual(cardBox.x + cardBox.width);
  expect(await card.evaluate(el => el.scrollWidth - el.clientWidth)).toBe(0);
});

test('Spotify search covers the library or all of Spotify, one type per tab', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  const { rpcCalls } = await mockBackend(page, { showCovers: true, spotify: true });
  const searches = () => rpcCalls.filter(call => call.method === 'search').map(call => call.kwargs);
  await page.goto('/#/library/spotify/playlists');

  // The library search filters the library and does not ask Spotify
  await page.getByRole('button', { name: 'Show search' }).click();
  await expect(page.getByRole('button', { name: 'Your library' })).toHaveAttribute('aria-pressed', 'true');
  await page.getByRole('textbox', { name: 'Search your library' }).fill('road');
  await expect(page.getByText('Road Trip')).toBeVisible();
  await expect(page.getByText('Hottest 100')).toHaveCount(0);
  expect(searches()).toEqual([]);
  await page.getByRole('textbox', { name: 'Search your library' }).fill('');

  await page.getByRole('button', { name: 'All of Spotify' }).click();
  const searchBox = page.getByRole('textbox', { name: 'Search all of Spotify' });
  await searchBox.fill('d');
  await expect(page.getByText('Type at least two letters to search Spotify.')).toBeVisible();
  await expect(page.getByText('Road Trip')).toBeHidden();
  await searchBox.fill('daft');

  // The Playlists tab finds playlists only
  await expect(page.getByText('Daft Punk Mix')).toBeVisible();
  await expect(page.getByText('Someone', { exact: true })).toBeVisible();
  await expect(page.getByText('One More Time')).toHaveCount(0);
  await expect(page.getByRole('button', { name: /Discovery/ })).toHaveCount(0);
  // Typing is debounced: no searches for the partial queries
  expect(searches().filter(({ query }) => ['d', 'da', 'daf', 'r', 'ro', 'roa'].includes(query))).toEqual([]);
  expect(searches().filter(({ query }) => query === 'daft')).toEqual([{ query: 'daft', types: 'playlist' }]);

  // The search follows the tab and keeps its query and scope
  await page.getByRole('tab', { name: 'Songs' }).click();
  await expect(page.getByRole('button', { name: 'All of Spotify' })).toHaveAttribute('aria-pressed', 'true');
  // Search results mix albums, so songs show their own cover
  await expect(
    page.getByRole('listitem').filter({ hasText: 'One More Time' }).getByRole('img', { name: 'Cover' }),
  ).toHaveAttribute('src', '/cover-cache/test-cover.png');
  await expect(page.getByText('Daft Punk Mix')).toHaveCount(0);
  await page.getByText('One More Time').click();
  await expect.poll(() => (
    rpcCalls.find(call => call.method === 'play_single')?.kwargs
  )).toEqual({ song_url: 'spotify:track:0DiWol3AO6WpXZgp0goxAV', provider: 'spotify' });

  await page.getByRole('tab', { name: 'Albums' }).click();
  await page.getByRole('button', { name: /Discovery/ }).click();
  expect(searches().map(({ types }) => types)).toEqual(['playlist', 'track', 'artist,album']);
  await expect(page).toHaveURL(/#\/library\/spotify\/albums\/Daft%20Punk\/Discovery\?content_uri=spotify%3Aalbum%3A2noRn2Aes5aoNVsU6iWThc/);
  expect(consoleErrors).toEqual([]);
});

test('translations load from a URL that changes with their content', async ({ page }) => {
  const localeRequests = [];
  page.on('request', request => {
    const { pathname, search } = new URL(request.url());
    if (pathname.startsWith('/locales/')) localeRequests.push(`${pathname}${search}`);
  });
  await mockBackend(page);
  await page.goto('/');

  await expect(page.getByRole('link', { name: 'Library' })).toBeVisible();
  // Regional variants like en-US don't exist and are not requested
  expect(localeRequests).toEqual([expect.stringMatching(/^\/locales\/en\/translation\.json\?v=[0-9a-f]{12}$/)]);
});

test('Spotify songs tab lists, filters and plays Liked Songs', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  const { rpcCalls } = await mockBackend(page, { showCovers: true, spotify: true });
  await page.goto('/#/library/spotify/songs');

  await expect(page.getByRole('tab', { name: 'Songs' })).toHaveAttribute('aria-selected', 'true');
  await expect(
    page.getByRole('listitem').filter({ hasText: 'Dreams' }).getByRole('img', { name: 'Cover' }),
  ).toHaveAttribute('src', '/cover-cache/test-cover.png');
  await page.getByText('Electric Love').click();
  await expect.poll(() => (
    rpcCalls.find(call => call.method === 'play_single')?.kwargs
  )).toEqual({ song_url: 'spotify:track:electric', provider: 'spotify' });

  await page.getByRole('button', { name: 'Show search' }).click();
  await page.getByRole('textbox', { name: 'Search your library' }).fill('cranberries');
  await expect(page.getByText('Dreams')).toBeVisible();
  await expect(page.getByText('Electric Love')).toHaveCount(0);
  expect(rpcCalls.filter(call => call.method === 'search')).toEqual([]);
  expect(consoleErrors).toEqual([]);
});

test('Spotify library is not reloaded when a search starts or ends', async ({ page }) => {
  const { rpcCalls } = await mockBackend(page, { spotify: true });
  await page.goto('/#/library/spotify/playlists');
  await expect(page.getByText('Road Trip')).toBeVisible();
  const libraryLoads = () => rpcCalls.filter(call => call.method === 'list_library_items').length;
  const loadsBefore = libraryLoads();

  await page.getByRole('button', { name: 'Show search' }).click();
  await page.getByRole('textbox', { name: 'Search your library' }).fill('road');
  await expect(page.getByText('Hottest 100')).toHaveCount(0);
  await page.getByRole('button', { name: 'All of Spotify' }).click();
  await expect(page.getByText('Daft Punk Mix')).toHaveCount(0);
  await expect(page.getByText('Road Trip')).toBeHidden();
  await page.getByRole('button', { name: 'Your library' }).click();
  await page.getByRole('textbox', { name: 'Search your library' }).fill('');
  await expect(page.getByText('Hottest 100')).toBeVisible();

  expect(libraryLoads()).toBe(loadsBefore);
});

test('Spotify podcasts and audiobooks can be browsed, played and found', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  const { rpcCalls } = await mockBackend(page, { spotify: true });
  await page.goto('/#/library/spotify/podcasts');

  await expect(page.getByText('Dinner with the Heelers')).toBeVisible();
  await expect(page.getByText('The Beach and Other Stories')).toHaveCount(0);

  await page.getByRole('tab', { name: 'Audiobooks' }).click();
  await page.getByRole('button', { name: /The Beach and Other Stories/ }).click();
  await expect(page.getByText('Chapter 2')).toBeVisible();
  await page.getByRole('button', { name: 'Play' }).click();
  await expect.poll(() => (
    rpcCalls.find(call => call.method === 'play_album')?.kwargs
  )).toEqual({
    albumartist: 'Bluey',
    album: 'The Beach and Other Stories',
    content_uri: 'spotify:show:beach',
    provider: 'spotify',
  });

  await page.getByRole('tab', { name: 'Podcasts' }).click();
  await page.getByRole('button', { name: 'Show search' }).click();
  await page.getByRole('button', { name: 'All of Spotify' }).click();
  await page.getByRole('textbox', { name: 'Search all of Spotify' }).fill('daft');
  await expect(page.getByText('Daft Punk Stories Podcast')).toBeVisible();
  await expect(page.getByText('Daft Punk: The Audiobook')).toHaveCount(0);
  await expect.poll(() => (
    rpcCalls.find(call => call.method === 'search')?.kwargs.types
  )).toBe('show');

  await page.getByRole('tab', { name: 'Audiobooks' }).click();
  await page.getByRole('button', { name: /Daft Punk: The Audiobook/ }).click();
  await expect(page).toHaveURL(/#\/library\/spotify\/audiobooks\/A%20Biographer\/Daft%20Punk%3A%20The%20Audiobook\?content_uri=spotify%3Ashow%3Adpbook/);
  expect(consoleErrors).toEqual([]);
});

test('Spotify playlists without shared tracks can still be played', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  const { rpcCalls } = await mockBackend(page, { spotify: true });
  await page.goto('/#/library/spotify/playlists');

  await expect(page.getByText('Me', { exact: true })).toBeVisible();
  await page.getByRole('button', { name: /Hottest 100/ }).click();

  await expect(page.getByText("Spotify doesn't share the tracks of playlists you don't own.", { exact: false })).toBeVisible();
  await page.getByRole('button', { name: 'Play' }).click();
  await expect.poll(() => (
    rpcCalls.find(call => call.method === 'play_album')?.kwargs
  )).toEqual({
    albumartist: 'triple j',
    album: 'Hottest 100',
    content_uri: 'spotify:playlist:theirs',
    provider: 'spotify',
  });
  expect(consoleErrors).toEqual([]);
});

test('Spotify search is hidden without the Spotify backend', async ({ page }) => {
  await mockBackend(page);
  await page.goto('/#/cards/0001234567/edit');

  await page.getByLabel('Actions').selectOption('play_music');

  await expect(page.getByRole('button', { name: 'Select music' })).toBeVisible();
  await expect(page.getByRole('textbox', { name: 'Search Spotify' })).toHaveCount(0);
});

test('Spotify settings store the client id', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  const { rpcCalls } = await mockBackend(page, { spotify: true });
  await page.goto('/#/settings');

  await expect(page.getByText('go-librespot: connected')).toBeVisible();
  await expect(page.getByRole('button', { name: 'Connect Spotify' })).toBeDisabled();
  await page.getByRole('textbox', { name: 'Client ID' }).fill(' my-client-id ');
  await page.getByRole('button', { name: 'Save client ID' }).click();

  await expect(page.getByText('Client ID saved.')).toBeVisible();
  await expect(page.getByRole('button', { name: 'Connect Spotify' })).toBeEnabled();
  expect(
    rpcCalls.find(call => call.method === 'set_client_id')?.kwargs,
  ).toEqual({ client_id: 'my-client-id' });
  expect(consoleErrors).toEqual([]);
});

test('Soloist settings guide pairing, store the API key and start an update', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  const { rpcCalls } = await mockBackend(page, { soloist: true, spotify: true });
  await page.goto('/#/settings');

  await expect(page.getByText('Spotify Soloist: connected')).toBeVisible();
  await expect(page.getByText('Spotify account: not paired')).toBeVisible();
  await expect(page.getByText(/pick “Phoniebox”/)).toBeVisible();
  await expect(page.getByText('Version 1.4.0.23')).toBeVisible();
  await expect(page.getByText('Downloaded on Nov 27, 2026')).toBeVisible();

  const apiKey = page.getByLabel('API key', { exact: true });
  await expect(apiKey).toHaveAttribute('type', 'password');
  await apiKey.fill(' spak_secret ');
  await page.getByRole('button', { name: 'Save API key' }).click();

  await expect(page.getByText('API key saved. Soloist restarted.')).toBeVisible();
  await expect(apiKey).toHaveValue('');
  await expect(page.getByText('An API key is saved. Enter a new one to replace it.')).toBeVisible();
  expect(
    rpcCalls.find(call => call.method === 'set_soloist_api_key')?.kwargs,
  ).toEqual({ api_key: 'spak_secret' });

  await page.getByRole('button', { name: 'Update now' }).click();
  await expect(page.getByText(/Downloading a fresh Soloist build/)).toBeVisible();
  expect(rpcCalls.some(call => call.method === 'update_soloist')).toBe(true);
  expect(consoleErrors).toEqual([]);
});

test('cards list shows what each card plays', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  await mockBackend(page, { showCovers: true });
  await page.route('**/api/v1/rpc', async (route, request) => {
    const payload = request.postDataJSON();
    const reply = result => route.fulfill({
      body: JSON.stringify({ id: payload.id, result }),
      contentType: 'application/json',
      status: 200,
    });
    if (payload.plugin === 'list_cards') {
      await reply({
        '04C0FD6F3E6180': {
          action: { args: ['Julia Donaldson', 'The Gruffalo', 'spotify:show:gruffalo', 'spotify'] },
          from_alias: 'play_album',
        },
        '5BAF97F9': {
          action: { args: ['spotify:track:manoutofyou', 'spotify'] },
          from_alias: 'play_single',
        },
        '0AB12C34': { action: { args: ['Kids/Mulan (1998)'] }, from_alias: 'play_folder' },
        '0AB12C35': { action: { args: [5] }, from_alias: 'change_volume' },
      });
      return;
    }
    if (payload.method === 'get_song_by_url') {
      const artist = 'Donny Osmond, Chorus - Mulan, Disney, Lea Salonga, BD Wong, Harvey Fierstein, Jerry Tondo';
      await reply([{ title: "I'll Make a Man Out of You", artist, cover_url: '/cover-cache/test-cover.png' }]);
      return;
    }
    if (payload.method === 'get_album_coverart') {
      await reply('test-cover.png');
      return;
    }
    await route.fallback();
  });
  await page.goto('/#/cards');

  const row = name => page.getByRole('link', { name });
  await expect(row(/The Gruffalo/)).toContainText('Julia Donaldson · Card 04C0FD6F3E6180');
  await expect(row(/The Gruffalo/)).toContainText('Spotify');
  await expect(row(/The Gruffalo/).getByRole('img', { name: 'Cover' })).toHaveAttribute('src', '/cover-cache/test-cover.png');
  // A long artist line truncates, but the card id stays readable left of the source pill
  const songRow = row(/Make a Man Out of You/);
  await expect(songRow).toContainText('Card 5BAF97F9');
  const [idBox, pillBox] = await Promise.all([
    songRow.getByText('5BAF97F9', { exact: true }).boundingBox(),
    songRow.getByText('Spotify', { exact: true }).boundingBox(),
  ]);
  expect(idBox.x + idBox.width).toBeLessThanOrEqual(pillBox.x);
  await expect(row(/Mulan \(1998\)/)).toContainText('Folder · Card 0AB12C34');
  await expect(row(/Mulan \(1998\)/)).toContainText('Local');
  await expect(row(/Change volume by/)).toContainText('Audio & Volume · 5 · Card 0AB12C35');
  await expect(row(/Change volume by/).getByText('Local')).toHaveCount(0);

  await row(/The Gruffalo/).click();
  await expect(page).toHaveURL(/#\/cards\/04C0FD6F3E6180\/edit/);
  expect(consoleErrors).toEqual([]);
});

test('cards with unknown songs still render their song URL', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  await mockBackend(page);
  await page.route('**/api/v1/rpc', async (route, request) => {
    const payload = request.postDataJSON();
    if (payload.plugin === 'list_cards') {
      await route.fulfill({
        body: JSON.stringify({
          id: payload.id,
          result: {
            '0001234567': {
              action: { args: ['spotify:track:T', 'spotify'] },
              from_alias: 'play_single',
              func: 'play_single',
            },
          },
        }),
        contentType: 'application/json',
        status: 200,
      });
      return;
    }
    if (payload.method === 'get_song_by_url') {
      await route.fulfill({
        body: JSON.stringify({ id: payload.id, result: [] }),
        contentType: 'application/json',
        status: 200,
      });
      return;
    }
    await route.fallback();
  });
  await page.goto('/#/cards/0001234567/edit');

  await expect(page.getByText('Selected song')).toBeVisible();
  await expect(page.getByText('Unknown title')).toBeVisible();
  expect(consoleErrors).toEqual([]);
});

test('cards route shows its loading state while RPC is pending', async ({ page }) => {
  const consoleErrors = collectConsoleErrors(page);
  let releaseRpc;
  const rpcGate = new Promise(resolve => {
    releaseRpc = resolve;
  });

  await mockBackend(page, { rpcGate });
  await page.goto('/#/cards');

  await expect(page.getByRole('progressbar')).toBeVisible();
  releaseRpc();
  await expect(page.getByText('0001234567')).toBeVisible();
  expect(consoleErrors).toEqual([]);
});

test('RPC failures leave navigation and an error state available', async ({ page }) => {
  await mockBackend(page, { failRpc: true });
  await page.goto('/#/cards');

  await expect(page.getByText('An error occurred while loading cards list.')).toBeVisible();
  await expect(page.getByRole('link', { name: 'Settings' })).toBeVisible();
  await expectStableLayout(page);
});

test('timer settings follow authoritative backend state', async ({ page }) => {
  const timerTopic = 'timers.timer_shutdown';
  const {
    publishEvent,
    rpcCalls,
    subscribedTopics,
  } = await mockBackend(page);
  await page.goto('/#/settings');

  const shutdownTimer = page.getByRole('listitem').filter({
    has: page.getByText('Shut Down', { exact: true }),
  });
  await expect.poll(() => Array.from(subscribedTopics)).toContain(timerTopic);
  publishEvent(timerTopic, {
    enabled: true,
    remaining_seconds: 3600,
  });
  await expect(page.getByText('1:00:00')).toBeVisible();
  await shutdownTimer.getByRole('button', { name: 'Cancel' }).click();
  await expect(
    shutdownTimer.getByRole('button', { name: 'Set timer' }),
  ).toBeVisible();
  await expect.poll(() => (
    rpcCalls.filter(call => (
      call.plugin === 'timer_shutdown' && call.method === 'cancel'
    )).length
  )).toBe(1);

  publishEvent(timerTopic, {
    enabled: true,
    remaining_seconds: 7200,
  });
  await expect(page.getByText('2:00:00')).toBeVisible();

  publishEvent(timerTopic, {
    enabled: false,
    remaining_seconds: 0,
  });
  const setTimer = shutdownTimer.getByRole('button', { name: 'Set timer' });
  await expect(setTimer).toBeVisible();
  await setTimer.click();
  const slider = page.getByRole('slider');
  await slider.press('ArrowRight');
  await slider.press('ArrowRight');
  await page.getByRole('button', { name: 'Start timer' }).click();

  await expect.poll(() => (
    rpcCalls.filter(call => (
      call.plugin === 'timer_shutdown' && call.method === 'start'
    ))
  )).toHaveLength(1);
  const [startCall] = rpcCalls.filter(call => (
    call.plugin === 'timer_shutdown' && call.method === 'start'
  ));
  expect(startCall.kwargs).toEqual({ wait_seconds: 300 });
  expect(rpcCalls.filter(call => (
    call.plugin === 'timer_shutdown' && call.method === 'cancel'
  ))).toHaveLength(1);
});
