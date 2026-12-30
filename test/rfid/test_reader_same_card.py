"""Tests of when the reader loop treats a card read again as placed again."""
import logging
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

import jukebox.plugs as plugin


def dummy_decorator(function):
    return function


# Import the reader with the plugin decorators disabled, so it does not register itself
with patch.multiple(plugin, initialize=dummy_decorator, finalize=dummy_decorator, atexit=dummy_decorator,
                    register=dummy_decorator):
    import components.rfid.reader as reader_module


class FakeReader:
    """Yields card IDs at given times of a fake clock."""

    def __init__(self, reads, clock):
        self.reads = reads
        self.clock = clock

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def __iter__(self):
        for at, card_id in self.reads:
            self.clock.now = at
            yield card_id


def run_reads(reads, same_id_delay=1.0, place_not_swipe=True, removal_delay=2.5):
    """Run the reader loop over ``reads`` = [(time, card_id)]; return the times the card's action ran."""
    clock = SimpleNamespace(now=0.0)
    runner = reader_module.ReaderRunner.__new__(reader_module.ReaderRunner)
    runner._logger = logging.getLogger('test')
    runner._reader_cfg_key = 'read_00'
    runner._reader_module = SimpleNamespace(ReaderClass=lambda key: FakeReader(reads, clock))
    runner._cfg_same_id_delay = same_id_delay
    runner._cfg_log_ignored_cards = False
    runner._same_card_gap = max(same_id_delay, removal_delay) if place_not_swipe else same_id_delay
    runner._timer_thread = SimpleNamespace(trigger=threading.Event(), ident=1) if place_not_swipe else None
    runner._cancel = threading.Event()
    runner._cancel.wait = Mock()
    runner.topic = 'rfid.card_id'

    calls = []
    action = {'package': 'player', 'plugin': 'ctrl', 'method': 'play_album_card', 'args': [], 'kwargs': {}}
    with patch.object(reader_module, 'time', SimpleNamespace(time=lambda: clock.now)), \
            patch.object(reader_module.publishing, 'get_publisher', return_value=MagicMock()), \
            patch.object(reader_module, 'cfg_cards', SimpleNamespace(get=lambda card_id, default=None: {})), \
            patch.object(reader_module, 'decode_card_command', return_value=action), \
            patch.object(reader_module.plugs, 'call_ignore_errors', side_effect=lambda *a, **k: calls.append(clock.now)):
        runner.run()
    return calls


# Card read every 0.5 s with one gap of 1.5 s: longer than same_id_delay, shorter than the removal delay
GAP = [(0.0, '42'), (0.5, '42'), (1.0, '42'), (2.5, '42'), (3.0, '42')]


def test_a_short_gap_keeps_a_placed_card_on_the_reader():
    assert run_reads(GAP) == [0.0]


def test_a_gap_longer_than_the_removal_delay_places_the_card_again():
    assert run_reads([(0.0, '42'), (3.0, '42')]) == [0.0, 3.0]


def test_swipe_readers_keep_using_same_id_delay():
    assert run_reads(GAP, place_not_swipe=False) == [0.0, 2.5]
