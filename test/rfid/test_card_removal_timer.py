"""Tests of the timer that detects card removal for place-not-swipe readers."""
import time
from unittest.mock import Mock, patch

import jukebox.plugs as plugin


def dummy_decorator(function):
    return function


# Import the reader with the plugin decorators disabled, so it does not register itself
with patch.multiple(plugin, initialize=dummy_decorator, finalize=dummy_decorator, atexit=dummy_decorator,
                    register=dummy_decorator):
    from components.rfid.reader import CardRemovalTimerClass


def run_timer(timeout, gap):
    """Read a card for a while, miss it for ``gap`` seconds, read it again; return the removal calls."""
    action = Mock()
    timer = CardRemovalTimerClass(action, timeout=timeout)
    timer.daemon = True
    timer.start()

    def read_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            timer.trigger.set()
            time.sleep(0.05)
            timer.trigger.clear()
            time.sleep(0.05)

    read_for(0.6)
    time.sleep(gap)
    read_for(0.6)
    return action.call_count


def test_a_gap_shorter_than_the_delay_is_not_a_removal():
    assert run_timer(timeout=1.0, gap=0.4) == 0


def test_a_gap_longer_than_the_delay_is_a_removal():
    assert run_timer(timeout=0.3, gap=1.0) == 1
