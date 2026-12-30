"""Import the display plugin with the plugin decorators disabled, so it does not register itself."""
from unittest.mock import patch

import jukebox.plugs as plugin


def dummy_decorator(function):
    return function


with patch.multiple(plugin, initialize=dummy_decorator, finalize=dummy_decorator, atexit=dummy_decorator,
                    register=dummy_decorator):
    import components.display  # noqa: F401
