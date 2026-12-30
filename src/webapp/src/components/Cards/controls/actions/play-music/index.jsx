import { useTranslation } from 'react-i18next';

import {
  createSearchParams,
  useNavigate,
} from 'react-router-dom';

import {
  Button,
  Grid,
  Typography,
} from '@mui/material';

import KeyboardArrowRightIcon from '@mui/icons-material/KeyboardArrowRight';

import { getActionAndCommand, getArgsValues } from '../../../utils';
import { usePlayerBackends } from '../../../../../utils/player-backends';

import SelectedAlbum from './selected-album';
import SelectedFolder from './selected-folder';
import SelectedSingle from './selected-single';
import ShuffleSetting from './shuffle-setting';
import SpotifySearch from './spotify-search';

const SelectPlayMusic = ({
  actionData,
  cardId,
  handleActionDataChange,
  contentSettings,
  setContentSettings,
}) => {
  const { t } = useTranslation();
  const navigate = useNavigate();
  const backends = usePlayerBackends();

  const { command } = getActionAndCommand(actionData);
  const values = getArgsValues(actionData);

  const selectMusic = () => {
    const searchParams = createSearchParams({
      isSelecting: true,
      cardId
    });

    navigate({
      pathname: '/library',
      search: `?${searchParams}`,
   });
  };

  return (
    <Grid container>
      {command &&
        <Grid size={12}>
          <Typography>
            {t(`cards.controls.actions.play-music.commands.${command}`)}
          </Typography>
        </Grid>
      }
      <Grid size={12}>
        {command === 'play_album' && <SelectedAlbum values={values} />}
        {command === 'play_folder' && <SelectedFolder values={values} />}
        {command === 'play_single' && <SelectedSingle values={values} />}
      </Grid>

      {/* Shuffle is a setting of the album or playlist (Spotify only for now) */}
      {command === 'play_album' && values[3] === 'spotify' && values[2] && setContentSettings &&
        <ShuffleSetting
          contentUri={values[2]}
          onChange={setContentSettings}
          pending={contentSettings}
          provider={values[3]}
        />
      }

      <Grid size={12} sx={{ display: 'flex', justifyContent: 'center' }}>
        <Button
          variant="outlined"
          onClick={selectMusic}
          endIcon={<KeyboardArrowRightIcon />}
        >
          {t('cards.controls.actions.play-music.button-label')}
        </Button>
      </Grid>

      {backends.includes('spotify') &&
        <SpotifySearch
          onSelect={(command, args) => handleActionDataChange('play_music', command, args)}
        />
      }
    </Grid>
  );
};

export default SelectPlayMusic;
