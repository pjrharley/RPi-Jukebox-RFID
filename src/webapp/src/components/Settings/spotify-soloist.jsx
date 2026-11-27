import { useState } from 'react';
import { useTranslation } from 'react-i18next';

import {
  Box,
  Button,
  CircularProgress,
  Grid,
  Link,
  TextField,
  Typography,
} from '@mui/material';

import request from '../../utils/request';

const API_KEY_PAGE = 'https://developer.spotify.com/dashboard/soloist';

const formatDate = (value, language) => {
  const date = value ? new Date(value) : null;
  if (!date || Number.isNaN(date.getTime())) return null;
  return date.toLocaleDateString(language, { year: 'numeric', month: 'short', day: 'numeric' });
};

// Soloist identifies itself as 'soloist 1.4.0.23 build ...': show the version number only
const versionNumber = (version) => (version || '').split(/\s+/)[1] || version;

const Pairing = ({ authStatus }) => {
  const { t } = useTranslation();

  if (!authStatus.engine_connected) {
    return (
      <Typography variant="body2" color="textSecondary">
        {t('settings.spotify.soloist.not-running')}
      </Typography>
    );
  }
  if (authStatus.paired) return null;
  return (
    <Typography variant="body2">
      {t('settings.spotify.soloist.pair-instructions', {
        device: authStatus.device_name || 'Phoniebox',
      })}
    </Typography>
  );
};

const UpdateStatus = ({ update = {} }) => {
  const { t, i18n } = useTranslation();
  const lastDownload = formatDate(update.last_download, i18n.language);
  const nextUpdate = formatDate(update.next_update, i18n.language);

  return (
    <>
      {update.version &&
        <Typography variant="body2">
          {t('settings.spotify.soloist.update.version', { version: versionNumber(update.version) })}
        </Typography>
      }
      <Typography variant="body2">
        {lastDownload
          ? t('settings.spotify.soloist.update.last-download', { date: lastDownload })
          : t('settings.spotify.soloist.update.never')}
      </Typography>
      {nextUpdate &&
        <Typography variant="body2">
          {t('settings.spotify.soloist.update.next-update', { date: nextUpdate })}
        </Typography>
      }
      {update.error &&
        <Typography variant="body2" color="error">
          {t('settings.spotify.soloist.update.error', { error: update.error })}
        </Typography>
      }
    </>
  );
};

const SettingsSoloist = ({ authStatus, onStatus }) => {
  const { t } = useTranslation();
  const [apiKey, setApiKey] = useState('');
  const [busy, setBusy] = useState(null);
  const [message, setMessage] = useState(null);

  const saveApiKey = async () => {
    setBusy('key');
    setMessage(null);
    const { result, error } = await request('spotifySetSoloistApiKey', { api_key: apiKey.trim() });
    setBusy(null);
    if (error) {
      setMessage({ type: 'error', text: t('settings.spotify.soloist.api-key.invalid') });
      return;
    }
    setApiKey('');
    if (result?.status) onStatus(result.status);
    setMessage(result?.error
      ? { type: 'error', text: t('settings.spotify.soloist.api-key.restart-error', { error: result.error }) }
      : { type: 'success', text: t('settings.spotify.soloist.api-key.save-success') });
  };

  const updateNow = async () => {
    setBusy('update');
    setMessage(null);
    const { result, error } = await request('spotifyUpdateSoloist');
    setBusy(null);
    setMessage(error || !result?.started
      ? {
        type: 'error',
        text: t('settings.spotify.soloist.update.start-error', { error: result?.error || error?.message || '' }),
      }
      : { type: 'success', text: t('settings.spotify.soloist.update.started') });
  };

  return (
    <Grid container spacing={1} sx={{ flexDirection: 'column' }}>
      <Pairing authStatus={authStatus} />

      <Typography variant="subtitle2">
        {t('settings.spotify.soloist.api-key.title')}
      </Typography>
      <Typography variant="body2" color="textSecondary">
        {t('settings.spotify.soloist.api-key.description')}
        {' '}
        <Link href={API_KEY_PAGE} target="_blank" rel="noopener noreferrer">
          {API_KEY_PAGE.replace('https://', '')}
        </Link>
      </Typography>
      <TextField
        fullWidth
        size="small"
        type="password"
        autoComplete="off"
        value={apiKey}
        onChange={(event) => setApiKey(event.target.value)}
        label={t('settings.spotify.soloist.api-key.label')}
        helperText={authStatus.api_key_configured
          ? t('settings.spotify.soloist.api-key.configured')
          : t('settings.spotify.soloist.api-key.missing')}
      />
      <Box>
        <Button
          variant="outlined"
          onClick={saveApiKey}
          disabled={Boolean(busy) || !apiKey.trim()}
        >
          {busy === 'key' ? <CircularProgress size={20} /> : t('settings.spotify.soloist.api-key.save')}
        </Button>
      </Box>

      <Typography variant="subtitle2">
        {t('settings.spotify.soloist.update.title')}
      </Typography>
      <UpdateStatus update={authStatus.update} />
      <Box>
        <Button variant="outlined" onClick={updateNow} disabled={Boolean(busy)}>
          {busy === 'update' ? <CircularProgress size={20} /> : t('settings.spotify.soloist.update.button')}
        </Button>
      </Box>

      {message &&
        <Typography
          variant="body2"
          color={message.type === 'error' ? 'error' : 'textSecondary'}
        >
          {message.text}
        </Typography>
      }
    </Grid>
  );
};

export default SettingsSoloist;
