import { useEffect, useState } from 'react';
import { useTranslation } from 'react-i18next';

import {
  Box,
  CircularProgress,
  List,
  Stack,
  Typography,
} from '@mui/material';

import request from '../../../utils/request';
import AlbumListItem from './albums/album-list/album-list-item';
import SongListItem from './albums/song-list/song-list-item';
import SectionLabel from './section-label';

const ALL_SEARCH_TYPES = 'track,album,artist,playlist,show,audiobook';
// Each Spotify library view searches the catalog for its own type only. Artists have no
// library view of their own: they are found with albums, and play like them.
const VIEW_SEARCH_TYPES = {
  songs: 'track',
  albums: 'artist,album',
  playlists: 'playlist',
  podcasts: 'show',
  audiobooks: 'audiobook',
};
const searchTypesForView = (view) => VIEW_SEARCH_TYPES[view] || ALL_SEARCH_TYPES;
const SEARCH_DELAY_MS = 400;
const MIN_QUERY_LENGTH = 2;

// Search results use the library's song and item shapes, so they play and
// assign to cards like any other library entry
const toSong = ({ uri, name, artists = [], duration_ms, cover_url }) => ({
  provider: 'spotify',
  file: uri,
  title: name,
  artist: artists.join(', '),
  duration: duration_ms == null ? undefined : duration_ms / 1000,
  cover_url,
});

const toItem = ({ uri, name, artists = [], cover_url, tracks_available }) => ({
  provider: 'spotify',
  content_uri: uri,
  albumartist: artists.join(', '),
  album: name,
  cover_url,
  tracks_available,
});

const groupResults = (results) => ({
  tracks: results.filter(({ type }) => type === 'track').map(toSong),
  artists: results.filter(({ type }) => type === 'artist').map(toItem),
  albums: results.filter(({ type }) => type === 'album').map(toItem),
  playlists: results.filter(({ type }) => type === 'playlist').map(toItem),
  podcasts: results.filter(({ type }) => type === 'show').map(toItem),
  audiobooks: results.filter(({ type }) => type === 'audiobook').map(toItem),
});

// Item sections below the songs, with the library view their items open in
const ITEM_SECTIONS = {
  artists: 'albums',
  albums: 'albums',
  playlists: 'playlists',
  podcasts: 'podcasts',
  audiobooks: 'audiobooks',
};

const Section = ({ kind, title, children }) => (
  <Box component="section" sx={{ width: '100%' }}>
    <SectionLabel kind={kind}>{title}</SectionLabel>
    <List sx={{ width: '100%' }}>
      {children}
    </List>
  </Box>
);

const SpotifyCatalog = ({ isSelecting, query, registerMusicToCard, view }) => {
  const { t } = useTranslation();
  const [results, setResults] = useState([]);
  const [error, setError] = useState(null);
  const [isLoading, setIsLoading] = useState(false);
  const trimmed = query.trim();
  const types = searchTypesForView(view);

  useEffect(() => {
    if (trimmed.length < MIN_QUERY_LENGTH) {
      setResults([]);
      setError(null);
      return undefined;
    }

    let isCurrent = true;
    setIsLoading(true);
    const timer = setTimeout(async () => {
      const { result, error: requestError } = await request('spotifySearch', {
        query: trimmed,
        types,
      });
      if (!isCurrent) return;
      setIsLoading(false);
      setError(requestError || null);
      setResults(Array.isArray(result) ? result : []);
    }, SEARCH_DELAY_MS);

    return () => {
      isCurrent = false;
      clearTimeout(timer);
    };
  }, [trimmed, types]);

  if (trimmed.length < MIN_QUERY_LENGTH) {
    return <Typography>{t('library.spotify.catalog-hint')}</Typography>;
  }
  if (isLoading) return <CircularProgress />;
  if (error) return <Typography>{t('library.spotify.search-error')}</Typography>;
  if (!results.length) return <Typography>{t('library.spotify.no-results')}</Typography>;

  const grouped = groupResults(results);
  const { tracks } = grouped;

  return (
    <Stack spacing={2} sx={{ width: '100%' }}>
      {tracks.length > 0 &&
        <Section kind="songs" title={t('library.spotify.songs')}>
          {tracks.map((song) => (
            <SongListItem
              key={song.file}
              isSelecting={isSelecting}
              registerMusicToCard={registerMusicToCard}
              showCover
              song={song}
            />
          ))}
        </Section>
      }
      {Object.entries(ITEM_SECTIONS).filter(([section]) => grouped[section].length > 0).map(([section, view]) => (
        <Section key={section} kind={section} title={t(`library.spotify.${section}`)}>
          {grouped[section].map((item) => (
            <AlbumListItem key={item.content_uri} view={view} {...item} />
          ))}
        </Section>
      ))}
    </Stack>
  );
};

export { groupResults, searchTypesForView };
export default SpotifyCatalog;
