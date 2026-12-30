import { expect, test } from 'vitest';

import { groupResults, searchTypesForView } from './spotify-catalog';

test('groupResults shapes Spotify search results like library songs and items', () => {
  const grouped = groupResults([
    { type: 'track', uri: 'spotify:track:T', name: 'Song', artists: ['A1', 'A2'], duration_ms: 1500, cover_url: 'art' },
    { type: 'album', uri: 'spotify:album:A', name: 'Album', artists: ['Band'], cover_url: 'cover' },
    { type: 'artist', uri: 'spotify:artist:R', name: 'Band', artists: ['Band'], tracks_available: false },
    { type: 'playlist', uri: 'spotify:playlist:P', name: 'Mix', artists: ['Owner'], tracks_available: false },
    { type: 'show', uri: 'spotify:show:POD', name: 'Podcast', artists: [] },
    { type: 'audiobook', uri: 'spotify:show:BOOK', name: 'Book', artists: ['Author'] },
  ]);

  expect(grouped.tracks).toEqual([
    { provider: 'spotify', file: 'spotify:track:T', title: 'Song', artist: 'A1, A2', duration: 1.5, cover_url: 'art' },
  ]);
  expect(grouped.albums).toEqual([{
    provider: 'spotify',
    content_uri: 'spotify:album:A',
    albumartist: 'Band',
    album: 'Album',
    cover_url: 'cover',
    tracks_available: undefined,
  }]);
  expect(grouped.artists).toEqual([expect.objectContaining({
    content_uri: 'spotify:artist:R', album: 'Band', albumartist: 'Band', tracks_available: false,
  })]);
  expect(grouped.playlists[0]).toMatchObject({ content_uri: 'spotify:playlist:P', tracks_available: false });
  expect(grouped.podcasts[0]).toMatchObject({ content_uri: 'spotify:show:POD', album: 'Podcast', albumartist: '' });
  expect(grouped.audiobooks[0]).toMatchObject({ content_uri: 'spotify:show:BOOK', album: 'Book', albumartist: 'Author' });
});

test('searchTypesForView searches only the type of the selected library view', () => {
  // Artists have no view of their own: they are found with albums
  expect(searchTypesForView('albums')).toBe('artist,album');
  expect(searchTypesForView('playlists')).toBe('playlist');
  expect(searchTypesForView('songs')).toBe('track');
  expect(searchTypesForView('podcasts')).toBe('show');
  expect(searchTypesForView('audiobooks')).toBe('audiobook');
  // An unknown view searches everything
  expect(searchTypesForView('other')).toBe('track,album,artist,playlist,show,audiobook');
});
