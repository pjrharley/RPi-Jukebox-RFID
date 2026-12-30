"""Tests of the HD44780 I²C driver against a fake RPLCD."""
import sys
from types import ModuleType
from unittest.mock import MagicMock, patch

import pytest

from components.display import hd44780_i2c


@pytest.fixture
def lcd():
    fake = MagicMock()
    module = ModuleType('RPLCD.i2c')
    module.CharLCD = MagicMock(return_value=fake)
    with patch.dict(sys.modules, {'RPLCD': ModuleType('RPLCD'), 'RPLCD.i2c': module}):
        yield fake, module.CharLCD


def test_parse_address():
    assert hd44780_i2c.parse_address('auto') is None
    assert hd44780_i2c.parse_address(None) is None
    assert hd44780_i2c.parse_address('0x3F') == 0x3F
    assert hd44780_i2c.parse_address(39) == 0x27


def test_only_changed_lines_are_written(lcd):
    fake, char_lcd = lcd
    screen = hd44780_i2c.Hd44780I2c(bus=1, address=0x27, cols=4, rows=2)
    assert char_lcd.call_args.kwargs['address'] == 0x27
    assert fake.create_char.call_count == 3

    screen.show(['abcd', 'efgh'])
    screen.show(['abcd', 'ijkl'])
    assert [c.args[0] for c in fake.write_string.call_args_list] == ['abcd', 'efgh', 'ijkl']


def test_auto_address_uses_the_first_that_answers(lcd):
    _, char_lcd = lcd
    with patch.object(hd44780_i2c, 'find_address', return_value=0x3F):
        hd44780_i2c.Hd44780I2c(bus=1, address='auto')
    assert char_lcd.call_args.kwargs['address'] == 0x3F


def test_no_lcd_found_is_an_error(lcd):
    with patch.object(hd44780_i2c, 'find_address', return_value=None), pytest.raises(OSError):
        hd44780_i2c.Hd44780I2c(bus=1, address='auto')


def test_close_clears_and_switches_the_backlight_off(lcd):
    fake, _ = lcd
    hd44780_i2c.Hd44780I2c(address=0x27).close()
    fake.clear.assert_called()
    assert fake.backlight_enabled is False
    fake.close.assert_called_once_with(clear=False)
