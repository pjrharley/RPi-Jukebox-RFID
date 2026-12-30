import { expect, test } from 'vitest';

import { buildActionData, getArgsValues } from '../../../utils';
import { isSpotifyLink, searchResultToCommand } from './spotify-search';

test('Spotify tracks become provider-aware play_single cards', () => {
  const [command, args] = searchResultToCommand({
    type: 'track',
    uri: 'spotify:track:T',
    name: 'Song',
    artists: ['Artist'],
  });

  expect(command).toBe('play_single');
  expect(getArgsValues(buildActionData('play_music', command, args)))
    .toEqual(['spotify:track:T', 'spotify']);
});

test('Spotify albums and playlists become provider-aware play_album cards', () => {
  for (const type of ['album', 'playlist']) {
    const [command, args] = searchResultToCommand({
      type,
      uri: `spotify:${type}:ID`,
      name: 'Title',
      artists: ['A1', 'A2'],
    });

    expect(command).toBe('play_album');
    expect(getArgsValues(buildActionData('play_music', command, args)))
      .toEqual(['A1, A2', 'Title', `spotify:${type}:ID`, 'spotify']);
  }
});

test('single episodes become play_single cards, so they resume', () => {
  const [command, args] = searchResultToCommand({ type: 'episode', uri: 'spotify:episode:E', name: 'Ep' });

  expect(command).toBe('play_single');
  expect(getArgsValues(buildActionData('play_music', command, args))).toEqual(['spotify:episode:E', 'spotify']);
});

test('linked content without details from Spotify still gets a name', () => {
  const [, args] = searchResultToCommand({ type: 'playlist', uri: 'spotify:playlist:P', name: null }, 'Spotify link');

  expect(getArgsValues(buildActionData('play_music', 'play_album', args)))
    .toEqual(['Spotify', 'Spotify link', 'spotify:playlist:P', 'spotify']);
});

test('isSpotifyLink tells share links and URIs from search text', () => {
  expect(isSpotifyLink('https://open.spotify.com/playlist/37i9dQZF1DXcBWIGoYBM5M?si=x')).toBe(true);
  expect(isSpotifyLink('https://open.spotify.com/intl-de/album/A')).toBe(true);
  expect(isSpotifyLink('spotify:artist:R')).toBe(true);
  expect(isSpotifyLink('This Is Iron Maiden')).toBe(false);
  expect(isSpotifyLink('spotify')).toBe(false);
});
