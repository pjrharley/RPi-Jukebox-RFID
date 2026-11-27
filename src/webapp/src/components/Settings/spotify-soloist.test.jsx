import { render, screen } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import {
  afterEach,
  expect,
  test,
  vi,
} from 'vitest';

import request from '../../utils/request';
import SettingsSoloist from './spotify-soloist';

vi.mock('../../utils/request', () => ({
  default: vi.fn(),
}));
vi.mock('react-i18next', () => ({
  useTranslation: () => ({
    i18n: { language: 'en' },
    // Render the key with its interpolation values, so tests can check both
    t: (key, values) => (values ? `${key} ${JSON.stringify(values)}` : key),
  }),
}));

const status = overrides => ({
  engine: 'soloist',
  engine_connected: true,
  paired: true,
  device_name: 'Kitchen',
  api_key_configured: true,
  update: {},
  ...overrides,
});

afterEach(() => {
  vi.clearAllMocks();
});

test('asks to pair only while Soloist runs unpaired', () => {
  const { rerender } = render(<SettingsSoloist authStatus={status({ paired: false })} onStatus={vi.fn()} />);
  expect(screen.getByText(/pair-instructions.*Kitchen/)).toBeInTheDocument();

  rerender(<SettingsSoloist authStatus={status({ engine_connected: false, paired: false })} onStatus={vi.fn()} />);
  expect(screen.getByText('settings.spotify.soloist.not-running')).toBeInTheDocument();
  expect(screen.queryByText(/pair-instructions/)).not.toBeInTheDocument();

  rerender(<SettingsSoloist authStatus={status()} onStatus={vi.fn()} />);
  expect(screen.queryByText(/pair-instructions|not-running/)).not.toBeInTheDocument();
});

test('shows update status and its last error', () => {
  render(<SettingsSoloist
    authStatus={status({
      update: { version: 'soloist 1.4.0.23 build 1795802503', error: 'download failed: HTTP 503' },
    })}
    onStatus={vi.fn()}
  />);

  expect(screen.getByText(/update.version.*"1.4.0.23"/)).toBeInTheDocument();
  expect(screen.getByText('settings.spotify.soloist.update.never')).toBeInTheDocument();
  expect(screen.getByText(/update.error.*HTTP 503/)).toBeInTheDocument();
});

test('reports a saved key that could not restart Soloist', async () => {
  const onStatus = vi.fn();
  request.mockResolvedValue({
    result: { status: status(), restarted: false, error: 'Unit soloist.service not found.' },
  });
  render(<SettingsSoloist authStatus={status({ api_key_configured: false })} onStatus={onStatus} />);

  await userEvent.type(screen.getByLabelText('settings.spotify.soloist.api-key.label'), 'spak_key');
  await userEvent.click(screen.getByRole('button', { name: 'settings.spotify.soloist.api-key.save' }));

  expect(request).toHaveBeenCalledWith('spotifySetSoloistApiKey', { api_key: 'spak_key' });
  expect(onStatus).toHaveBeenCalledWith(status());
  expect(await screen.findByText(/restart-error.*not found/)).toBeInTheDocument();
});

test('reports a rejected key', async () => {
  request.mockResolvedValue({ error: new Error('This does not look like a Soloist API key') });
  render(<SettingsSoloist authStatus={status()} onStatus={vi.fn()} />);

  await userEvent.type(screen.getByLabelText('settings.spotify.soloist.api-key.label'), 'nope');
  await userEvent.click(screen.getByRole('button', { name: 'settings.spotify.soloist.api-key.save' }));

  expect(await screen.findByText('settings.spotify.soloist.api-key.invalid')).toBeInTheDocument();
});

test('reports an update that could not start', async () => {
  request.mockResolvedValue({ result: { started: false, error: 'no such unit' } });
  render(<SettingsSoloist authStatus={status()} onStatus={vi.fn()} />);

  await userEvent.click(screen.getByRole('button', { name: 'settings.spotify.soloist.update.button' }));

  expect(request).toHaveBeenCalledWith('spotifyUpdateSoloist');
  expect(await screen.findByText(/start-error.*no such unit/)).toBeInTheDocument();
});
