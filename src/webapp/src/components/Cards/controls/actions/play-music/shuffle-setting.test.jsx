import { render, screen, waitFor } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import { expect, test, vi } from 'vitest';

import request from '../../../../../utils/request';
import ShuffleSetting, { choiceFor } from './shuffle-setting';

vi.mock('../../../../../utils/request', () => ({
  default: vi.fn(),
}));
vi.mock('react-i18next', () => ({
  useTranslation: () => ({ t: key => key.split('.').pop() }),
}));

test('choiceFor maps the setting to the select value', () => {
  expect(choiceFor(true)).toBe('on');
  expect(choiceFor(false)).toBe('off');
  expect(choiceFor(null)).toBe('default');
  expect(choiceFor(undefined)).toBe('default');
});

test('shows the stored setting and reports a change without saving it', async () => {
  request.mockResolvedValue({
    result: { shuffle: null, defaults: { shuffle: false }, supported: ['shuffle'] },
  });
  const onChange = vi.fn();
  const user = userEvent.setup();
  render(<ShuffleSetting contentUri="spotify:album:A" provider="spotify" onChange={onChange} />);

  const select = await screen.findByRole('combobox');
  expect(select).toHaveTextContent('default-off');
  expect(request).toHaveBeenCalledWith('getContentSettings', { content_uri: 'spotify:album:A', provider: 'spotify' });

  await user.click(select);
  await user.click(screen.getByRole('option', { name: 'on' }));

  expect(onChange).toHaveBeenCalledWith({ content_uri: 'spotify:album:A', provider: 'spotify', shuffle: true });
  expect(request).not.toHaveBeenCalledWith('setContentSettings', expect.anything());
});

test('shows an unsaved choice for the same content', async () => {
  request.mockResolvedValue({
    result: { shuffle: true, defaults: { shuffle: true }, supported: ['shuffle'] },
  });
  render(
    <ShuffleSetting
      contentUri="spotify:playlist:P"
      provider="spotify"
      pending={{ content_uri: 'spotify:playlist:P', provider: 'spotify', shuffle: false }}
      onChange={vi.fn()}
    />,
  );

  expect(await screen.findByRole('combobox')).toHaveTextContent('off');
});

test('is hidden for content without a shuffle setting', async () => {
  request.mockResolvedValue({
    result: { shuffle: null, defaults: { shuffle: null }, supported: [] },
  });
  const { container } = render(<ShuffleSetting contentUri="spotify:show:S" provider="spotify" onChange={vi.fn()} />);

  await waitFor(() => expect(request).toHaveBeenCalled());
  expect(container).toBeEmptyDOMElement();
});
