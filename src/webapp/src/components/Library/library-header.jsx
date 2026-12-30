import { useState } from "react";
import {
  useLocation,
  useNavigate,
} from 'react-router-dom';
import { useTranslation } from 'react-i18next';

import {
  Box,
  Grid,
  IconButton,
  Tab,
  Tabs,
  TextField,
  ToggleButton,
  ToggleButtonGroup,
} from "@mui/material";

import SearchIcon from '@mui/icons-material/Search';

// What the search of the Spotify source covers: the user's library, or the whole Spotify catalog
export const SEARCH_SCOPES = {
  library: 'library',
  catalog: 'catalog',
};

const LibraryHeader = ({
  handleMusicFilter,
  handleSearchScope,
  musicFilter,
  searchScope,
  sources,
}) => {
  const { pathname, search: urlSearch } = useLocation();
  const navigate = useNavigate();
  const { t } = useTranslation();
  const [showSearchInput, setShowSearchInput] = useState(false);

  const pathParts = pathname.split('/').filter(Boolean);
  const activeSource = pathParts[1] || 'overview';
  const activeView = pathParts[2];
  const source = sources.find(({ id }) => id === activeSource);
  const sourceIds = ['overview', ...sources.map(({ id }) => id)];
  const sourceValue = sourceIds.includes(activeSource) ? activeSource : false;

  const navigateTo = (path) => {
    localStorage.setItem('libraryLastListView', path);
    navigate(`/library/${path}${urlSearch}`);
  };

  const isSpotify = activeSource === 'spotify';
  const searchesCatalog = isSpotify && searchScope === SEARCH_SCOPES.catalog;
  let searchLabel = t('library.header.search-label');
  if (isSpotify) {
    searchLabel = searchesCatalog
      ? t('library.header.search-catalog-label')
      : t('library.header.search-library-label');
  }

  const iconLabel = showSearchInput
    ? t('library.header.search-hide')
    : t('library.header.search-show');

  return (
    <Grid container size={12} sx={{ marginBottom: '8px' }}>
      <Box
        sx={{
          borderBottom: 1,
          borderColor: 'divider',
          display: 'flex',
          minWidth: 0,
          width: '100%',
        }}
      >
        <Tabs
          aria-label={t('library.header.sources-label')}
          onChange={(_event, value) => {
            const nextSource = sources.find(({ id }) => id === value);
            const firstView = nextSource?.views?.[0]?.id;
            navigateTo(
              value === 'overview' || !firstView
                ? 'overview'
                : `${value}/${firstView}`,
            );
          }}
          scrollButtons="auto"
          value={sourceValue}
          variant="scrollable"
          sx={{ flex: 1, minWidth: 0 }}
        >
          <Tab label={t('library.header.overview')} value="overview" />
          {sources.map(({ id, label }) => (
            <Tab
              key={id}
              label={t(`library.sources.${id}`, { defaultValue: label })}
              value={id}
            />
          ))}
        </Tabs>
        <IconButton
          aria-label={iconLabel}
          color={showSearchInput ? 'primary' : undefined}
          onClick={() => setShowSearchInput(!showSearchInput)}
          title={iconLabel}
        >
          <SearchIcon />
        </IconButton>
      </Box>
      {source?.views?.length > 1 &&
        <Tabs
          aria-label={t('library.header.views-label')}
          onChange={(_event, value) => navigateTo(`${source.id}/${value}`)}
          scrollButtons="auto"
          value={source.views.some(({ id }) => id === activeView) ? activeView : false}
          variant="scrollable"
          sx={{ borderBottom: 1, borderColor: 'divider', width: '100%' }}
        >
          {source.views.map(({ id, label }) => (
            <Tab
              key={id}
              label={t(`library.header.${id}`, { defaultValue: label })}
              value={id}
            />
          ))}
        </Tabs>
      }
      {showSearchInput && isSpotify &&
        <ToggleButtonGroup
          aria-label={t('library.header.search-scope-label')}
          exclusive
          fullWidth
          onChange={(_event, value) => {
            // Clicking the selected button again would clear the selection
            if (value) handleSearchScope(value);
          }}
          size="small"
          sx={{ marginTop: 1 }}
          value={searchScope}
        >
          <ToggleButton value={SEARCH_SCOPES.library}>
            {t('library.header.search-scope-library')}
          </ToggleButton>
          <ToggleButton value={SEARCH_SCOPES.catalog}>
            {t('library.header.search-scope-catalog')}
          </ToggleButton>
        </ToggleButtonGroup>
      }
      {showSearchInput &&
        <TextField
          autoFocus
          focused
          fullWidth
          id="library-search"
          label={searchLabel}
          onChange={handleMusicFilter}
          size="small"
          sx={{ marginTop: 1 }}
          value={musicFilter}
          variant="outlined"
        />
      }
    </Grid>
  );
}

export default LibraryHeader;
