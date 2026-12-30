"""Tests of how the RC522 reader waits for cards."""
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

sys.modules.setdefault('pirc522', MagicMock())

with patch('jukebox.cfghandler.get_handler', MagicMock()):
    from components.rfid.hardware.rc522_spi import rc522_spi


class Clock:
    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def reader(reads):
    rdr = rc522_spi.ReaderClass.__new__(rc522_spi.ReaderClass)
    rdr.pin_irq = 24
    rdr._keep_running = True
    rdr._last_read = None
    rdr.device = SimpleNamespace(wait_for_tag=Mock())
    rdr._read_function = Mock(side_effect=reads)
    return rdr


def test_waits_for_the_irq_until_a_card_is_read_then_polls():
    clock = Clock()
    rdr = reader(['', '42', '', '42'])
    with patch.object(rc522_spi, 'time', clock):
        assert [rdr.read_card() for _ in range(4)] == ['', '42', '', '42']

    # Only the first two reads waited for the IRQ: after a card is read, it is polled for
    assert rdr.device.wait_for_tag.call_count == 2


def test_goes_back_to_the_irq_when_the_card_stays_away():
    clock = Clock()
    rdr = reader(['42'] + [''] * 40)
    with patch.object(rc522_spi, 'time', clock):
        for _ in range(41):
            rdr.read_card()

    # The first read and the reads after POLL_AFTER_READ seconds without the card wait for the IRQ
    polls = int(rc522_spi.ReaderClass.POLL_AFTER_READ / rc522_spi.ReaderClass.POLL_INTERVAL)
    # (give or take one poll, as the fake clock adds up floats)
    assert rdr.device.wait_for_tag.call_count in (40 - polls, 41 - polls)
