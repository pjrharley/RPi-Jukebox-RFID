import { useEffect, useState } from 'react';
import { useTranslation } from 'react-i18next';

import {
  Grid,
  MenuItem,
  TextField,
} from '@mui/material';

import request from '../../../../../utils/request';

// The select's values and the setting they stand for: null uses the default for the content type
const SHUFFLE_CHOICES = { default: null, on: true, off: false };

const choiceFor = (shuffle) => (
  shuffle === true ? 'on' : shuffle === false ? 'off' : 'default'
);

// Shuffle setting of the selected album or playlist. It belongs to the content, not to
// the card, and is saved together with the card (see ActionsControls).
const ShuffleSetting = ({ contentUri, provider, pending, onChange }) => {
  const { t } = useTranslation();
  const [settings, setSettings] = useState(null);

  useEffect(() => {
    let isCurrent = true;
    setSettings(null);
    const fetchSettings = async () => {
      const { result } = await request('getContentSettings', { content_uri: contentUri, provider });
      if (isCurrent && result) setSettings(result);
    };
    fetchSettings();
    return () => {
      isCurrent = false;
    };
  }, [contentUri, provider]);

  if (!settings?.supported?.includes('shuffle')) return null;

  const isPending = pending?.content_uri === contentUri && pending?.provider === provider;
  const value = choiceFor(isPending ? pending.shuffle : settings.shuffle);
  const defaultLabel = t(
    settings.defaults?.shuffle
      ? 'cards.controls.actions.play-music.shuffle.default-on'
      : 'cards.controls.actions.play-music.shuffle.default-off',
  );

  return (
    <Grid size={12} sx={{ marginTop: '20px' }}>
      <TextField
        fullWidth
        helperText={t('cards.controls.actions.play-music.shuffle.helper')}
        label={t('cards.controls.actions.play-music.shuffle.label')}
        onChange={(event) => onChange({
          content_uri: contentUri,
          provider,
          shuffle: SHUFFLE_CHOICES[event.target.value],
        })}
        select
        size="small"
        value={value}
      >
        <MenuItem value="default">{defaultLabel}</MenuItem>
        <MenuItem value="on">{t('cards.controls.actions.play-music.shuffle.on')}</MenuItem>
        <MenuItem value="off">{t('cards.controls.actions.play-music.shuffle.off')}</MenuItem>
      </TextField>
    </Grid>
  );
};

export { choiceFor };
export default ShuffleSetting;
