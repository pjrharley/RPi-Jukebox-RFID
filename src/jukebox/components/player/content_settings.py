# RPi-Jukebox-RFID Version 3
# Copyright (c) See file LICENSE in project root folder
"""Playback settings of individual content: an album, a playlist, later also a music folder.

Settings belong to the content, not to a card: every card for an album, and playing the
album from the Web App, use the same settings. This follows the ``folder.conf`` of Version 2.
Currently only ``shuffle`` is stored; ``None`` means "use the default for the content type".

The settings are kept in a YAML file that can be edited by hand, grouped by provider::

    spotify:
      spotify:album:4aawyAB9vmqN3uQ7FjRGTy:
        shuffle: true

Writes are atomic. A file that cannot be read is logged and treated as empty, so a broken
file never stops playback.
"""
import logging
import os
import threading
from typing import Optional

from ruamel.yaml import YAML

logger = logging.getLogger('jb.player')

#: Settings a content entry may hold
SETTING_KEYS = ('shuffle',)


class ContentSettingsStore:
    """Persistent playback settings per provider and content URI.

    :param path: YAML file the settings are kept in, or None to keep them in memory only
    """

    def __init__(self, path: Optional[str] = None):
        self.path = path
        self._lock = threading.Lock()
        self._yaml = YAML(typ='safe')
        self._yaml.default_flow_style = False
        self._entries = self._load()

    def _load(self) -> dict:
        if not self.path:
            return {}
        try:
            with open(self.path) as f:
                data = self._yaml.load(f)
        except FileNotFoundError:
            return {}
        except Exception as e:
            logger.warning(f"Could not read content settings '{self.path}', ignoring them: {e}")
            return {}
        if data is None:
            return {}
        if not isinstance(data, dict):
            logger.warning(f"Content settings '{self.path}' are not a mapping, ignoring them")
            return {}
        # Keep only well-formed entries: provider -> content URI -> settings
        return {
            str(provider): {str(uri): dict(settings) for uri, settings in contents.items() if isinstance(settings, dict)}
            for provider, contents in data.items() if isinstance(contents, dict)
        }

    def _save(self):
        if not self.path:
            return
        tmp_path = f"{self.path}.tmp"
        try:
            with open(tmp_path, 'w') as f:
                self._yaml.dump(self._entries, f)
            os.replace(tmp_path, self.path)
        except OSError as e:
            logger.error(f"Could not save content settings '{self.path}': {e}")

    def get(self, provider: str, content_uri: str) -> dict:
        """Return the settings of ``content_uri`` (an empty dict if it has none)."""
        with self._lock:
            return dict(self._entries.get(provider, {}).get(content_uri, {}))

    def update(self, provider: str, content_uri: str, **settings) -> dict:
        """Change settings of ``content_uri``; a value of None removes that setting.

        :return: The content's settings after the change
        :raises ValueError: for an unknown setting
        """
        unknown = set(settings) - set(SETTING_KEYS)
        if unknown:
            raise ValueError(f"Unknown content setting(s): {', '.join(sorted(unknown))}")
        with self._lock:
            contents = self._entries.setdefault(provider, {})
            entry = contents.setdefault(content_uri, {})
            for key, value in settings.items():
                if value is None:
                    entry.pop(key, None)
                else:
                    entry[key] = value
            # Leave no empty entries behind
            if not entry:
                del contents[content_uri]
            if not contents:
                del self._entries[provider]
            self._save()
            return dict(entry)
