"""Tests of the per-content playback settings store."""
import pytest

from components.player.content_settings import ContentSettingsStore

ALBUM = 'spotify:album:A'


def test_settings_persist_and_reload(tmp_path):
    path = tmp_path / 'content_settings.yaml'
    ContentSettingsStore(str(path)).update('spotify', ALBUM, shuffle=True)

    assert ContentSettingsStore(str(path)).get('spotify', ALBUM) == {'shuffle': True}
    # Grouped by provider and readable by hand
    assert 'spotify:' in path.read_text()
    assert not (tmp_path / 'content_settings.yaml.tmp').exists()


def test_unknown_content_has_no_settings(tmp_path):
    store = ContentSettingsStore(str(tmp_path / 'missing.yaml'))

    assert store.get('spotify', ALBUM) == {}
    assert store.get('mpd', 'folder') == {}


def test_none_removes_a_setting_and_empty_entries(tmp_path):
    path = tmp_path / 'content_settings.yaml'
    store = ContentSettingsStore(str(path))
    store.update('spotify', ALBUM, shuffle=False)

    assert store.update('spotify', ALBUM, shuffle=None) == {}
    assert ContentSettingsStore(str(path))._entries == {}


def test_settings_are_kept_per_provider():
    store = ContentSettingsStore()
    store.update('spotify', 'X', shuffle=True)
    store.update('mpd', 'X', shuffle=False)

    assert store.get('spotify', 'X') == {'shuffle': True}
    assert store.get('mpd', 'X') == {'shuffle': False}


def test_unknown_settings_are_rejected():
    with pytest.raises(ValueError, match='repeat'):
        ContentSettingsStore().update('spotify', ALBUM, repeat=True)


def test_returned_settings_are_copies():
    store = ContentSettingsStore()
    store.update('spotify', ALBUM, shuffle=True)
    store.get('spotify', ALBUM)['shuffle'] = False

    assert store.get('spotify', ALBUM) == {'shuffle': True}


@pytest.mark.parametrize('content', [
    'not: [valid',
    '- a list\n- not a mapping\n',
    'spotify: just a string\n',
])
def test_unreadable_file_is_ignored(tmp_path, content, caplog):
    path = tmp_path / 'content_settings.yaml'
    path.write_text(content)

    store = ContentSettingsStore(str(path))

    assert store.get('spotify', ALBUM) == {}
    # A broken file is replaced by the next change, not merged into
    store.update('spotify', ALBUM, shuffle=True)
    assert ContentSettingsStore(str(path)).get('spotify', ALBUM) == {'shuffle': True}
