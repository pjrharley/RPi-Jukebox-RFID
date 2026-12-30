"""
Character LCD with an HD44780 controller behind a PCF8574 I²C adapter ("1602 I2C" modules)

Uses `RPLCD <https://rplcd.readthedocs.io>`_. Common modules answer on address 0x27
(PCF8574T) or 0x3F (PCF8574AT); ``auto`` tries both.
"""

import logging
from typing import Iterable, List, Optional, Union

from .layout import GLYPHS

logger = logging.getLogger('jb.display.hd44780')

#: Addresses PCF8574 LCD adapters ship with, tried in this order by ``auto``
COMMON_ADDRESSES = (0x27, 0x3F)


def find_address(bus: int, candidates: Iterable[int] = COMMON_ADDRESSES) -> Optional[int]:
    """Return the first of ``candidates`` that answers on I²C ``bus``, or None."""
    from smbus2 import SMBus
    with SMBus(bus) as smbus:
        for address in candidates:
            try:
                smbus.read_byte(address)
                return address
            except OSError:
                continue
    return None


def parse_address(value: Union[str, int, None]) -> Optional[int]:
    """Return the I²C address of a config value (``0x27``, ``39`` or ``'0x27'``), or None for ``auto``."""
    if value is None or str(value).strip().lower() in ('', 'auto'):
        return None
    if isinstance(value, int):
        return value
    return int(str(value).strip(), 0)


class Hd44780I2c:
    """Write whole lines to the LCD, sending only the lines that changed."""

    def __init__(self, bus: int = 1, address: Union[str, int, None] = 'auto', cols: int = 16, rows: int = 2):
        from RPLCD.i2c import CharLCD

        resolved = parse_address(address)
        if resolved is None:
            resolved = find_address(bus)
            if resolved is None:
                raise OSError(f"No LCD found on I²C bus {bus} at {', '.join(hex(a) for a in COMMON_ADDRESSES)}")
        logger.info(f"Character LCD {cols}x{rows} on I²C bus {bus}, address {hex(resolved)}")
        self.cols = cols
        self.rows = rows
        self._lcd = CharLCD(i2c_expander='PCF8574', address=resolved, port=bus, cols=cols, rows=rows,
                            charmap='A00', auto_linebreaks=False, backlight_enabled=True)
        for slot, bitmap in GLYPHS.items():
            self._lcd.create_char(slot, bitmap)
        self._lcd.clear()
        self._shown: List[Optional[str]] = [None] * rows
        self._backlight = True

    def show(self, lines: List[str]):
        """Show ``lines``, each exactly ``cols`` characters."""
        for row, line in enumerate(lines[:self.rows]):
            if line != self._shown[row]:
                self._lcd.cursor_pos = (row, 0)
                self._lcd.write_string(line)
                self._shown[row] = line

    def backlight(self, on: bool):
        if on != self._backlight:
            self._lcd.backlight_enabled = on
            self._backlight = on

    def close(self):
        """Clear the display and switch the backlight off, e.g. before the box powers down."""
        try:
            self._lcd.clear()
            self._lcd.backlight_enabled = False
        finally:
            self._lcd.close(clear=False)
